"""CUDA D3 inverse rays and native resampling; public fitted trajectory only."""
from collections import OrderedDict
import ctypes as ct
import numpy as np
from .reconstruction_support import correction_reach_m
from .unroll_cuda import CudaRaster, pointer

RAY = np.dtype([(name, '<f8') for name in
                ('axis', 'phase', 'ox', 'oy', 'oz', 'tx', 'ty', 'tz', 'rx', 'ry', 'rz')]+[('lattice', '<i8')])
CURVED_FITTED_RAY = np.dtype([('ray', RAY), ('frame', '<f8', (4,))])


def row_rays(model, coefficients):
    p = model.sampler.projection
    axis = p['x_axis_m']
    local = model.ray_parameters(np.arange(len(p)), coefficients)
    dx, dq, roll, pitch = local[:, :4].T
    ca, sa, cb, sb = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch)
    rays = np.empty(len(p), RAY)
    rays['axis'] = axis
    rays['phase'] = p['theta_rad']-2*np.pi*p['segment']
    theta = rays['phase']+dq/model.radius
    ry = ca*np.sin(theta)-sa*np.cos(theta)
    rz = sa*np.sin(theta)+ca*np.cos(theta)
    rays['ox'] = axis+dx+model.height*sb*ca
    if model.wall is not None:
        rays['axis'] = axis + dx
        rays['ox'] = model.height * sb * ca
    lateral = local[:, 4] if local.shape[1] >= 6 else 0.
    rays['oy'] = lateral-model.height*sa
    rays['oz'] = (local[:, 5] if local.shape[1] >= 6 else local[:, 4] if local.shape[1] == 5 else 0.)+model.height*(cb*ca-1.)
    rays['tx'], rays['tz'] = cb, -sb
    rays['rx'], rays['ry'], rays['rz'] = sb*rz, ry, cb*rz
    rays['ty'] = 0.
    body_yaw = model.body_yaw(rays['axis'], model.body_heading)
    if body_yaw is not None:
        c, s = np.cos(body_yaw), np.sin(body_yaw)
        ox, oy = rays['ox'].copy(), -model.height*sa
        rays['ox'], rays['oy'] = c*ox-s*oy, lateral+s*ox+c*oy
    yaw = local[:, 6] if local.shape[1] == 7 else None
    if body_yaw is not None:
        yaw = body_yaw if yaw is None else yaw+body_yaw
    if yaw is not None:
        cy, syaw = np.cos(yaw), np.sin(yaw)
        rays['tx'], rays['ty'] = cy*cb, syaw*cb
        rays['rx'], rays['ry'] = cy*(sb*rz)-syaw*ry, syaw*(sb*rz)+cy*ry
    rays['lattice'] = p['lattice_row']
    if model.wall is None:
        return rays
    # The fitted row and its camera frame are constant throughout rasterization.
    result = np.empty(len(rays), CURVED_FITTED_RAY)
    result['ray'] = rays
    for start in range(0, len(rays), 65536):
        batch = slice(start, start + 65536)
        centre, heading, _ = model.wall.alignment.frame(rays['axis'][batch])
        result['frame'][batch] = np.column_stack((centre, np.cos(heading), np.sin(heading)))
    return result


class GlobalCudaRaster(CudaRaster):
    def __init__(self, model, coefficients, fusion=None, *, library_path=None, cache_native=False):
        curved = model.wall is not None
        if curved and fusion is not None:
            raise ValueError('curved CUDA resampling requires unblended radiometry')
        self.model = model
        self.fusion = fusion
        self.gains = None
        self.curve_windows = None
        coefficients = np.asarray(coefficients, float)
        if coefficients.shape != (model.size,) or not np.isfinite(coefficients).all():
            raise ValueError('finite fitted trajectory coefficients required')
        if np.any(abs(coefficients) > model.coefficient_bounds()+1e-7):
            raise ValueError('trajectory exceeds declared physical bounds')
        # Match the CPU's conservative band selection; this is not an image warp.
        self.margin = correction_reach_m(model.radius, model.height)
        self.band_x = model.band_extents(coefficients)
        self.support_axes = model.sampler.projection['x_axis_m']
        if curved and model.scale_index is not None:
            scale = coefficients[model.scale_index] * model.scale
            self.support_axes = self.support_axes + scale * (self.support_axes - model.scale_reference_m)
        self.rays = row_rays(model, coefficients)
        super().__init__(model.sampler, library_path=library_path)
        try:
            if curved:
                from .curve_projection import cuda_alignment_table
                table = cuda_alignment_table(self.wall.alignment)
                bind = self.lib.ssb_unroll_curved_global_bind
                bind.argtypes, bind.restype = [ct.c_void_p, ct.c_void_p, ct.c_int], ct.c_int
                self.check(bind(self.handle, pointer(table), len(table)))
                self.curved_global_band = self.lib.ssb_unroll_curved_global_band
                self.curved_global_band.argtypes = [ct.c_void_p, ct.c_int, *([ct.c_void_p] * 4), ct.c_int,
                                                     ct.c_int, ct.c_int, ct.c_double, ct.c_double]
                self.curved_global_band.restype = ct.c_int
                if cache_native and hasattr(self.lib, 'ssb_unroll_curved_cache_slots'):
                    self.bind_curve_cache()
            self.lib.ssb_unroll_global_abi.argtypes = []
            self.lib.ssb_unroll_global_abi.restype = ct.c_int
            if self.lib.ssb_unroll_global_abi() != 3:
                raise RuntimeError('unsupported CUDA global ABI')
            self.lib.ssb_unroll_global_depth.argtypes = [ct.c_void_p, ct.c_void_p]
            self.lib.ssb_unroll_global_depth.restype = ct.c_int
            if curved and model.relief is not None:
                depth_abi = self.lib.ssb_unroll_curved_global_depth_abi
                depth_abi.argtypes, depth_abi.restype = [], ct.c_int
                if depth_abi() != 1:
                    raise RuntimeError('unsupported curved CUDA radial depth ABI')
            self.lib.ssb_unroll_global_band.argtypes = [ct.c_void_p, ct.c_int, ct.c_void_p,
                ct.c_void_p, ct.c_void_p, ct.c_void_p, ct.c_int, ct.c_int, ct.c_int, ct.c_double, ct.c_double]
            self.lib.ssb_unroll_global_band.restype = ct.c_int
            if fusion is not None:
                from .seam_fusion import calibration_values
                self.gains, self.feather_columns = calibration_values(fusion, model)
                self.lib.ssb_unroll_fusion_abi.restype = ct.c_int
                if self.lib.ssb_unroll_fusion_abi() != 1:
                    raise RuntimeError('unsupported CUDA fusion ABI')
                for name in ('begin', 'gain'):
                    function = getattr(self.lib, 'ssb_unroll_fusion_'+name)
                    function.argtypes = [ct.c_void_p, ct.c_double]
                    function.restype = ct.c_int
        except BaseException:
            self.close()
            raise

    def candidate_bands(self, xs):
        return [i for i, (lo, hi) in enumerate(self.band_x)
                if hi+self.margin >= xs[0] and lo-self.margin <= xs[-1]]

    def describe(self):
        if self.wall is not None:
            result = dict(super().describe(), curved_global_abi=1, surface_relief=self.model.relief is not None,
                          geometry='fitted curved public rays; double inverse, 10 iterations, 1e-8 m support threshold')
            if self.curve_windows is not None:
                result['native_row_cache'] = dict(slots=self.curve_slots, rows_per_slot=self.curve_slot_rows,
                                                  requested_rows=self.curve_requested,
                                                  uploaded_rows=self.curve_uploaded, hits=self.curve_hits)
            return result
        return dict(super().describe(), fusion_abi=1 if self.fusion is not None else None, global_abi=3, surface_relief=self.model.relief is not None,
                    geometry='fitted Rz(constant axis yaw) Ry(pitch) Rx(roll); independent lateral/heave origin; double inverse, 10 iterations, 1e-8 m support threshold')

    def tile(self, angles, xs, bands=None):
        angles = np.asarray(angles, np.float64)
        xs = np.ascontiguousarray(xs, np.float64)
        if (angles.ndim != 1 or xs.ndim != 1 or not len(angles) or not len(xs) or
                not np.isfinite(angles).all() or not np.isfinite(xs).all() or np.any(np.diff(xs) < 0)):
            raise ValueError('finite ordered one-dimensional CUDA grid required')
        self.check(self.lib.ssb_unroll_begin(self.handle, len(angles), len(xs), pointer(xs)))
        qs = np.ascontiguousarray(angles*self.model.radius)
        if self.model.relief is not None:
            depth = np.ascontiguousarray(self.model.relief.depth(xs[None, :], qs[:, None]), np.float64)
            if depth.shape != (len(qs), len(xs)):
                raise ValueError('shared radial depth must match the CUDA output tile')
            if np.any(depth):
                self.check(self.lib.ssb_unroll_global_depth(self.handle, pointer(depth)))
        if self.wall is not None:
            self.curved_global_tile(angles, xs, bands)
            return self.finish(len(angles), len(xs))
        if self.fusion is not None:
            self.check(self.lib.ssb_unroll_fusion_begin(self.handle, self.feather_columns))
        for band in (self.candidate_bands(xs) if bands is None else bands):
            lo, hi = self.band_x[band]
            left = int(np.searchsorted(xs, lo-self.margin))
            right = int(np.searchsorted(xs, hi+self.margin, side='right'))
            if right <= left:
                continue
            a, b = self.sampler.bounds[band]
            phase = self.sampler.phases[band]
            angular_margin = self.margin/self.model.radius
            if angles.max() < phase[0]-angular_margin or angles.min() > phase[-1]+angular_margin:
                continue
            # Extra rows retain both bracketing samples at the loading boundary.
            first = max(0, int(np.searchsorted(phase, angles.min()-angular_margin))-2)+a
            last = min(b-a, int(np.searchsorted(phase, angles.max()+angular_margin, side='right'))+2)+a
            if (last-first)*self.sampler.native.shape[1] > 128 << 20:
                raise ValueError('CUDA native input exceeds 128 MiB')
            samples = np.ascontiguousarray(self.sampler.native.raw(np.arange(first, last)))
            axes = np.ascontiguousarray(self.sampler.projection['x_axis_m'][first:last])
            rays = np.ascontiguousarray(self.rays[first:last])
            if self.fusion is not None:
                self.check(self.lib.ssb_unroll_fusion_gain(self.handle, float(self.gains[band])))
            self.check(self.lib.ssb_unroll_global_band(self.handle, last-first, pointer(samples), pointer(axes),
                pointer(rays), pointer(qs), left, right, band, self.model.radius, self.sampler.footprint))
        shape = (len(angles), len(xs))
        image = np.empty(shape, np.float32)
        count = np.empty(shape, np.uint16)
        source = np.empty(shape, np.int16)
        self.check(self.lib.ssb_unroll_finish(self.handle, pointer(image), pointer(count), pointer(source)))
        return image, count, source

    def curved_global_tile(self, angles, xs, bands):
        radius = self.model.radius
        qs = np.ascontiguousarray(angles * radius)
        curvature = float(np.max(np.abs(self.wall.alignment.curvatures)))
        low, high = self.sampler.axial_span
        tile_angle_min, tile_angle_max = angles.min(), angles.max()
        for band in self.candidate_bands(xs) if bands is None else bands:
            lo, hi = self.band_x[band]
            left = int(np.searchsorted(xs, lo - self.margin))
            right = int(np.searchsorted(xs, hi + self.margin, side='right'))
            if right <= left:
                continue
            axis_min, axis_max = lo - self.sampler.axial_span[0], hi - self.sampler.axial_span[1]
            distance = max(abs(xs[left] - axis_max), abs(xs[right - 1] - axis_min)) + self.margin
            side = .5 * curvature * distance**2 * (1 + radius * curvature)
            if side >= radius:
                raise ValueError('curved CUDA tile exceeds the local reconstruction bounds')
            angular_margin = self.margin / radius + np.arcsin(side / radius) + self.sampler.footprint
            q_lo, q_hi = tile_angle_min - angular_margin, tile_angle_max + angular_margin
            if not -np.pi < q_lo <= q_hi < np.pi or q_hi - q_lo >= np.pi:
                raise ValueError('curved CUDA tile exceeds the continuous angular search interval')
            phase = self.sampler.phases[band]
            if q_hi < phase[0] or q_lo > phase[-1]:
                continue
            a, _ = self.sampler.bounds[band]
            first = a + max(0, int(np.searchsorted(phase, q_lo)) - 1)
            last = a + min(len(phase), int(np.searchsorted(phase, q_hi, side='right')) + 1)
            # The inverse can only sample the uploaded exposures. Limit the
            # launch to their own axial envelope, including the original pose
            # correction margin, while keeping the angular brackets unchanged.
            exposure_axes = self.support_axes[first:last]
            left = max(left, int(np.searchsorted(xs, exposure_axes.min() + low - self.margin)))
            right = min(right, int(np.searchsorted(xs, exposure_axes.max() + high + self.margin, side='right')))
            if right <= left:
                continue
            if (last - first) * self.sampler.native.shape[1] > 128 << 20:
                raise ValueError('curved CUDA native input exceeds 128 MiB')
            self.render_curved_band(band, first, last, qs, left, right)

    def bind_curve_cache(self):
        signatures = dict(slots=[], rows=[ct.c_void_p], clear=[ct.c_void_p],
                          upload=[ct.c_void_p, ct.c_int, ct.c_int, *([ct.c_void_p] * 3)],
                          band=[ct.c_void_p, ct.c_int, ct.c_int, ct.c_int, ct.c_void_p,
                                ct.c_int, ct.c_int, ct.c_int, ct.c_double, ct.c_double])
        for name, args in signatures.items():
            symbol = 'ssb_unroll_curved_cached_band' if name == 'band' else 'ssb_unroll_curved_cache_'+name
            function = getattr(self.lib, symbol)
            function.argtypes, function.restype = args, ct.c_int
        self.curve_slots = self.lib.ssb_unroll_curved_cache_slots()
        self.curve_slot_rows = self.lib.ssb_unroll_curved_cache_rows(self.handle)
        self.curve_windows = OrderedDict()
        self.curve_requested = self.curve_uploaded = self.curve_hits = 0

    def render_curved_band(self, band, first, last, qs, left, right):
        nrows = last - first
        native = self.sampler.native
        arguments = pointer(qs), left, right, band, self.model.radius, self.sampler.footprint
        windows = self.curve_windows
        if windows is not None:
            self.curve_requested += nrows
            if nrows <= self.curve_slot_rows:
                slot, begin, end = windows.pop(band, (-1, first, first))
                if begin <= first and last <= end:
                    self.curve_hits += 1
                else:
                    if slot < 0:
                        if len(windows) >= self.curve_slots:
                            _, (slot, _, _) = windows.popitem(last=False)
                        else:
                            used = {row[0] for row in windows.values()}
                            slot = next(i for i in range(self.curve_slots) if i not in used)
                    band_begin, band_end = self.sampler.bounds[band]
                    # Adjacent angular tiles normally advance through the same band.
                    # Only the original requested subsection reaches the kernel.
                    if first < begin:
                        begin, end = max(band_begin, last - self.curve_slot_rows), last
                    else:
                        begin, end = first, min(band_end, first + self.curve_slot_rows)
                    samples = native.raw_range(begin, end)
                    nominal = self.nominal_curve_rows(band, begin, end)
                    fitted = self.rays[begin:end]
                    self.check(self.lib.ssb_unroll_curved_cache_upload(
                        self.handle, slot, end - begin, pointer(samples), pointer(nominal), pointer(fitted)))
                    self.curve_uploaded += end - begin
                windows[band] = slot, begin, end
                self.check(self.lib.ssb_unroll_curved_cached_band(self.handle, slot, first - begin, nrows, *arguments))
                return
            if windows:
                self.check(self.lib.ssb_unroll_curved_cache_clear(self.handle))
                windows.clear()
            self.curve_uploaded += nrows
        samples = native.raw_range(first, last)
        nominal = self.nominal_curve_rows(band, first, last)
        fitted = self.rays[first:last]
        self.check(self.curved_global_band(self.handle, nrows, pointer(samples), pointer(nominal),
                                           pointer(fitted), *arguments))
