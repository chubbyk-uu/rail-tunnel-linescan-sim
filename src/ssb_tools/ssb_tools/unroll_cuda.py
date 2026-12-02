"""Bounded CUDA tile adapter; inputs are measured mappings, flat parameters and uint8 native rows."""
import ctypes as ct
from pathlib import Path
import numpy as np
from ament_index_python.packages import get_package_prefix
from .session import sha256_file

ROW = np.dtype([('lower', '<i4'), ('upper', '<i4'), ('weight', '<f8'),
                ('supported', '<i4'), ('reserved', '<i4')])
CURVE_ROW = np.dtype([('frame', '<f8', (4,)), ('phase', '<f8'), ('cosine', '<f8'), ('sine', '<f8'),
                      ('lattice', '<i8')])


def pointer(array):
    if not array.flags.c_contiguous: raise ValueError('CUDA input must be contiguous')
    return ct.c_void_p(array.ctypes.data)


class CudaRaster:
    def __init__(self, sampler, library_path=None):
        self.sampler = sampler
        self.wall = getattr(sampler, 'wall', None)
        self.curve_station_cache = None
        self.path = Path(library_path) if library_path is not None else cuda_library_path()
        self.lib = ct.CDLL(str(self.path))
        signatures = {
            'abi': ([], ct.c_int), 'error': ([], ct.c_char_p),
            'create': ([ct.c_int, ct.c_void_p, ct.c_void_p, ct.c_void_p, ct.c_void_p, ct.c_void_p, ct.c_void_p], ct.c_void_p),
            'destroy': ([ct.c_void_p], None), 'device': ([ct.c_void_p], ct.c_char_p),
            'peak_bytes': ([ct.c_void_p], ct.c_size_t),
            'begin': ([ct.c_void_p, ct.c_int, ct.c_int, ct.c_void_p], ct.c_int),
            'band': ([ct.c_void_p, ct.c_int, ct.c_void_p, ct.c_void_p,
                      ct.c_void_p, ct.c_int, ct.c_int, ct.c_int], ct.c_int),
            'finish': ([ct.c_void_p, ct.c_void_p, ct.c_void_p, ct.c_void_p], ct.c_int),
        }
        for name, (args, result) in signatures.items():
            function = getattr(self.lib, 'ssb_unroll_'+name)
            function.argtypes, function.restype = args, result
        if self.lib.ssb_unroll_abi() != 2: raise RuntimeError('unsupported CUDA unroll ABI')
        if self.wall is not None:
            self.lib.ssb_unroll_curve_abi.argtypes, self.lib.ssb_unroll_curve_abi.restype = [], ct.c_int
            if self.lib.ssb_unroll_curve_abi() != 1:
                raise RuntimeError('unsupported CUDA curved unroll ABI')
            operation = self.lib.ssb_unroll_curve_band
            operation.argtypes = [ct.c_void_p, ct.c_int, *[ct.c_void_p] * 4, ct.c_double, ct.c_double,
                                  ct.c_int, ct.c_int, ct.c_int]
            operation.restype = ct.c_int
        native = np.ascontiguousarray(sampler.offsets, np.float64)
        output = np.ascontiguousarray(sampler.output_offsets, np.float64)
        valid = np.ascontiguousarray(sampler.geometry_valid, np.uint8)
        if (native.ndim != 1 or len(native) < 2 or native.shape != output.shape or
            native.shape != valid.shape or not np.isfinite(native).all() or
            not np.isfinite(output).all() or not np.all(np.diff(native) > 0) or
            not np.all(np.diff(output) > 0) or not valid.any()):
            raise ValueError('invalid measured CUDA mapping')
        source = sampler.native
        if not hasattr(source, 'raw') or source.shape[1] != len(native):
            raise ValueError('CUDA requires uint8 native rows with flat parameters')
        self.flat = [np.ascontiguousarray(source.offset, np.float32), np.ascontiguousarray(source.gain, np.float32),
                     np.ascontiguousarray(source.valid, np.uint8)]
        self.handle = self.lib.ssb_unroll_create(len(native), pointer(native), pointer(output), pointer(valid),
                                                 *map(pointer, self.flat))
        if not self.handle: raise RuntimeError(self.lib.ssb_unroll_error().decode())

    def check(self, result):
        if result: raise RuntimeError('CUDA unroll: '+self.lib.ssb_unroll_error().decode())

    def close(self):
        if self.handle:
            self.lib.ssb_unroll_destroy(self.handle); self.handle = None

    def describe(self):
        return dict(name='cuda', device=self.lib.ssb_unroll_device(self.handle).decode(),
                    library=str(self.path), abi=2, native_input='uint8 raw rows, flat-corrected in kernel',
                    library_sha256=sha256_file(self.path),
                    allocated_peak_bytes=self.lib.ssb_unroll_peak_bytes(self.handle),
                    allocation_budget_bytes=256 << 20,
                    geometry_precision='float64', radiometry_precision='float32; fmad disabled',
                    curved_abi=1 if self.wall is not None else None)

    def tile(self, angles, xs, bands=None):
        sampler = self.sampler
        angles = np.asarray(angles, np.float64)
        xs = np.ascontiguousarray(xs, np.float64)
        if angles.ndim != 1 or xs.ndim != 1 or not np.isfinite(angles).all() or not np.isfinite(xs).all():
            raise ValueError('finite one-dimensional CUDA grid required')
        self.check(self.lib.ssb_unroll_begin(self.handle, len(angles), len(xs), pointer(xs)))
        bands = range(len(sampler.segments)) if bands is None else bands
        if self.wall is not None:
            self.curved_bands(angles, xs, bands)
            return self.finish(len(angles), len(xs))
        usable = sampler.output_offsets[sampler.geometry_valid]
        for band in bands:
            lo, hi, weight, supported = sampler.row_sources(band, angles)
            if not np.any(supported): continue
            axes = sampler.projection['x_axis_m'][np.r_[lo[supported], hi[supported]]]
            left = int(np.searchsorted(xs, axes.min()+usable[0], side='left'))
            right = int(np.searchsorted(xs, axes.max()+usable[-1], side='right'))
            if right <= left: continue
            # Compact contiguous acquisition range: no full-image GPU upload.
            first = int(min(lo.min(), hi.min())); last = int(max(lo.max(), hi.max()))+1
            if (last-first)*sampler.native.shape[1] > 128 << 20:
                raise ValueError('CUDA native input exceeds 128 MiB')
            samples = np.ascontiguousarray(sampler.native.raw(np.arange(first, last)))
            axis = np.ascontiguousarray(sampler.projection['x_axis_m'][first:last])
            rows = np.zeros(len(angles), ROW)
            rows['lower'] = lo-first; rows['upper'] = hi-first
            rows['weight'] = weight; rows['supported'] = supported
            self.check(self.lib.ssb_unroll_band(self.handle, last-first, pointer(samples),
                       pointer(axis), pointer(rows), left, right, band))
        return self.finish(len(angles), len(xs))

    def curved_bands(self, angles, xs, bands):
        sampler = self.sampler
        radius, alignment = self.wall.radius, self.wall.alignment
        curvature = float(np.max(np.abs(alignment.curvatures)))
        axes = sampler.projection['x_axis_m']
        low_offset, high_offset = sampler.axial_span
        angle_min, angle_max = angles.min(), angles.max()
        if self.curve_station_cache is None or not np.array_equal(xs, self.curve_station_cache[0]):
            centres, headings, _ = alignment.frame(xs)
            stations = np.column_stack((centres, np.cos(headings), np.sin(headings)))
            self.curve_station_cache = xs.copy(), stations
        stations = self.curve_station_cache[1]
        queries = np.column_stack((angles, radius * np.sin(angles), radius * np.cos(angles)))
        for band in bands:
            low, high = sampler.band_x[band]
            left = int(np.searchsorted(xs, low))
            right = int(np.searchsorted(xs, high, side='right'))
            if right <= left:
                continue
            a, b = sampler.bounds[band]
            axis_min, axis_max = low - sampler.axial_span[0], high - sampler.axial_span[1]
            distance = max(abs(xs[left] - axis_max), abs(xs[right - 1] - axis_min))
            # Difference in lateral coordinates between the wall and camera
            # frames is bounded by integrating heading change over this reach.
            side = .5 * curvature * distance**2 * (1 + radius * curvature)
            if side >= radius:
                raise ValueError('curved CUDA band exceeds the local geometric search bounds')
            padding = np.arcsin(side / radius) + sampler.footprint
            first_phase, last_phase = angle_min - padding, angle_max + padding
            if not -np.pi < first_phase <= last_phase < np.pi or last_phase - first_phase >= np.pi:
                raise ValueError('curved CUDA tile exceeds the continuous angular search interval')
            phase = sampler.phases[band]
            if last_phase < phase[0] or first_phase > phase[-1]:
                continue
            first = a + max(0, int(np.searchsorted(phase, first_phase)) - 1)
            end = a + min(len(phase), int(np.searchsorted(phase, last_phase, side='right')) + 1)
            # The angular bracket loads a subset of the helix. Its station
            # range and calibrated axial reach bound the only possible hits.
            exposure_axes = axes[first:end]
            left = max(left, int(np.searchsorted(xs, exposure_axes.min() + low_offset)))
            right = min(right, int(np.searchsorted(xs, exposure_axes.max() + high_offset, side='right')))
            if right <= left:
                continue
            if (end - first) * sampler.native.shape[1] > 128 << 20:
                raise ValueError('curved CUDA native input exceeds 128 MiB')
            rows = self.nominal_curve_rows(band, first, end)
            samples = sampler.native.raw_range(first, end)
            self.check(self.lib.ssb_unroll_curve_band(self.handle, len(rows), pointer(samples), pointer(rows),
                       pointer(stations), pointer(queries), radius, sampler.footprint, left, right, band))

    def nominal_curve_rows(self, band, first, last):
        a, _ = self.sampler.bounds[band]
        s = slice(first, last)
        rows = np.empty(last - first, CURVE_ROW)
        rows['frame'] = np.column_stack((self.wall.centres[s], self.wall.cosine[s], self.wall.sine[s]))
        rows['phase'] = self.sampler.phases[band][first - a:last - a]
        rows['cosine'], rows['sine'] = np.cos(rows['phase']), np.sin(rows['phase'])
        rows['lattice'] = self.sampler.projection['lattice_row'][s]
        return rows

    def finish(self, nq, nx):
        shape = nq, nx
        image = np.empty(shape, np.float32); count = np.empty(shape, np.uint16)
        source = np.empty(shape, np.int16)
        self.check(self.lib.ssb_unroll_finish(self.handle, pointer(image), pointer(count), pointer(source)))
        return image, count, source


def cuda_library_path():
    return Path(get_package_prefix('ssb_core'))/'lib/libssb_unroll_cuda.so'
