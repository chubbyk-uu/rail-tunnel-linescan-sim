"""Independently check the archived physics-only curved vehicle journey."""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
import yaml

from .mission_plan import nominal_cruise_speed
from .physical_world import check, sha256, snapshot_inputs
from .planar_alignment import PlanarAlignment
from .robot_geometry import mount_geometry
from .validate_contact import STARTUP_S


def project(alignment, xy):
    """Find the centreline station from world XY, independently of encoder counts."""
    lo, hi = alignment.stations[[0, -1]]
    grid = np.linspace(lo, hi, int(np.ceil((hi - lo) / .025)) + 1)
    tree = cKDTree(alignment.frame(grid)[0])
    result = []
    for points in np.array_split(xy, max(1, int(np.ceil(len(xy) / 8192)))):
        s = grid[tree.query(points)[1]]
        for _ in range(3):
            centre, yaw, k = alignment.frame(s)
            tangent = np.column_stack((np.cos(yaw), np.sin(yaw)))
            normal = np.column_stack((-tangent[:, 1], tangent[:, 0]))
            delta = points - centre
            s = np.clip(s + np.sum(delta * tangent, axis=1) /
                        (1 - k * np.sum(delta * normal, axis=1)), lo, hi)
        centre, yaw, k = alignment.frame(s)
        delta = points - centre
        lateral = -np.sin(yaw) * delta[:, 0] + np.cos(yaw) * delta[:, 1]
        result.append(np.column_stack((s, yaw, k, lateral)))
    return np.concatenate(result).T


def read_csv(path):
    return np.genfromtxt(path if path.exists() else path.with_suffix('.csv.gz'), delimiter=',', names=True)


def validate(root):
    snapshot, world, spec = snapshot_inputs(root)
    c = yaml.safe_load((snapshot / 'capture.yaml').read_text())
    physical = check(c, spec, world, snapshot / 'physical_manifest.json', snapshot=snapshot)
    motion = c['motion']
    curve, stop = motion['curve_dynamics'], motion['distance_stop']
    alignment = PlanarAlignment(curve['curvature_knots'])
    robot = spec['robot']
    measure = robot['measuring_wheel']
    base_z, _ = mount_geometry(c)
    summary = json.loads((root / 'summary.json').read_text())
    truth = read_csv(root / 'evaluation/contact.csv')
    a = truth[truth['t'] >= 0]
    b = read_csv(root / 'metadata/encoders.csv')
    step = motion['sample_period_s']
    if (len(a) <= 1 or not np.array_equal(a['t'], b['t'])
            or not np.allclose(np.diff(a['t']), step, rtol=0, atol=1e-9)
            or abs(a['t'][0]) > 1e-9 or abs(a['t'][-1] - summary['end_s']) > 1e-9):
        raise ValueError('incomplete or misaligned contact and encoder diagnostics')
    position = np.column_stack([a[n] for n in ('x', 'y', 'z')])
    station, tangent_yaw, k, lateral = project(alignment, position[:, :2])
    yaw_error = np.remainder(a['yaw'] - tangent_yaw + np.pi, 2 * np.pi) - np.pi
    rotation = Rotation.from_euler('ZYX', np.column_stack([a[n] for n in ('yaw', 'pitch', 'roll')]))
    forward = rotation.apply([1., 0., 0.])
    dt = np.gradient(a['t'])
    speeds, slips, heights, slides = [], [], [], []
    wheel_excess = {}
    for side, sign in (('left', 1), ('right', -1)):
        radius = c['truth'][f'odo_{side}_diameter_m'] / 2
        slide = a[f'measure_slide_{side}']
        local = np.column_stack((np.full(len(a), measure['x_m']),
                                 np.full(len(a), sign * curve['drive_half_span_m']),
                                 radius - base_z + slide))
        centre = position + rotation.apply(local)
        velocity = np.gradient(centre, a['t'], axis=0)
        speed = np.sum(velocity * forward, axis=1)
        slip = a[f'{side}_rate'] * radius - speed
        wheel_excess[side] = float(np.sum(slip * dt))
        speeds.append(speed)
        slips.append(abs(slip))
        heights.append(abs(centre[:, 2] - radius))
        slides.append(abs(slide))
    slip = np.max(slips, axis=0)
    slip_limit = .001
    slip_p99 = np.percentile(slip, 99)
    peak = np.argmax(slip)
    slip_sections = []
    for lo, hi in zip(alignment.stations[:-1], alignment.stations[1:]):
        within = (station >= lo) & (station < hi)
        if within.any():
            slip_sections.append(dict(station_m=[float(lo), float(hi)], samples=int(within.sum()),
                                      p99_m_s=float(np.percentile(slip[within], 99))))
    height_error = np.max(heights)
    slide_margin = measure['travel_m'] - np.max(slides)
    forward_speed = np.min(speeds, axis=0)
    reverse = np.sum(-np.minimum(forward_speed, 0.) * dt)
    held = b['t'] >= b['t'][-1] - stop['hold_s'] + step
    scan_error = np.max(abs(b['theta_target'] - b['scan']))
    odometer = c['odometer']
    count = odometer['ppr'] * odometer['edges_per_cycle'] * odometer['gear_ratio']
    dl, dr = (c['calibration'][f'odo_{side}_diameter_m'] for side in ('left', 'right'))
    estimated = np.pi * (b['count_left'] * dl + b['count_right'] * dr) / (2 * count)
    target = np.deg2rad(motion['start_theta_deg']) + 2 * np.pi * estimated / motion['advance_per_rev_m']
    settled = truth[(truth['t'] >= -.5) & (truth['t'] < 0)]
    after = a['t'] >= STARTUP_S
    deflection = c['truth']['wheel_compliance']['static_deflection_m']
    spring_names = [n for n in a.dtype.names if n.startswith('suspension_')]
    compression = np.column_stack([a[n][after] for n in spring_names])
    static = np.column_stack([settled[n] for n in spring_names]).mean()
    heave = np.max(abs(a['z'][after] - (base_z - deflection)))
    turn_rates, expected_turns = {}, set()
    # Evaluate the sign at cruising speed within each constant-radius section.
    wheel_rates = a['right_rate'] * c['truth']['odo_right_diameter_m'] / 2 - (
        a['left_rate'] * c['truth']['odo_left_diameter_m'] / 2)
    cruise = nominal_cruise_speed(c)
    at_speed = np.interp(a['t'], b['t'], b['command_speed']) >= .95 * cruise
    for name, curvature in (('left', np.max(alignment.curvatures)), ('right', np.min(alignment.curvatures))):
        i = np.flatnonzero(np.isclose(alignment.curvatures[:-1], curvature) &
                          np.isclose(alignment.curvatures[1:], curvature))
        start, end = motion['start_x_m'], motion['start_x_m'] + stop['target_m']
        overlap = np.minimum(alignment.stations[i + 1], end) - np.maximum(alignment.stations[i], start)
        if curvature and (overlap > .5).any():
            expected_turns.add(name)
        mask = np.isclose(k, curvature) & at_speed
        if curvature and mask.any():
            turn_rates[name] = float(np.median(wheel_rates[mask]))
    endpoint_error = station[-1] - motion['start_x_m'] - stop['target_m']
    norm_speed = np.linalg.norm(np.column_stack([a[n] for n in ('vx', 'vy', 'vz')]), axis=1)
    physical_park = norm_speed[a['t'] >= b['t'][held][0]].max()
    max_curvature = np.max(abs(alignment.curvatures))
    clearance = robot.get('guide_bearing_clearance_m', .0002)
    # Allow the guide clearance, the rail-box approximation, and the sagitta
    # between the vehicle centre and the fore/aft guide locations.
    lateral_limit = 1.25 * clearance + robot['wheelbase_m'] ** 2 * max_curvature / 8
    checks = dict(complete=summary['complete'], physical_world=physical['passed'],
                  archived_config=sha256(snapshot / 'capture.yaml') == summary['config']['sha256'],
                  encoder_distance=np.max(abs(estimated - b['s_hat'])) < 1e-10,
                  encoder_scan_target=np.max(abs(target - b['theta_target'])) < 1e-9,
                  encoder_target_and_park=held.sum() > 1 and
                  np.max(abs(b['s_hat'][held] - stop['target_m'])) <= stop['tolerance_m'] and
                  np.max(abs(b['encoder_speed'][held])) <= stop['speed_tolerance_m_s'] and
                  np.max(abs(b['command_speed'][held])) == 0.,
                  physical_park=physical_park < stop['speed_tolerance_m_s'],
                  lateral_guidance=np.max(abs(lateral)) < lateral_limit,
                  attitude=max(np.max(abs(a[n])) for n in ('roll', 'pitch')) < .02,
                  no_reverse=reverse < 5e-4 and not (forward_speed[at_speed] < -1e-4).any(),
                  small_longitudinal_slip=slip_p99 < slip_limit and slip[peak] < .005,
                  measuring_wheels_on_rail=height_error < 1e-4 and slide_margin > 1e-3,
                  supported=heave < 3e-3, wheels_always_loaded=np.min(compression) > 0,
                  static_deflection=abs(static / deflection - 1) < .02,
                  scan_tracking=scan_error < .012,
                  wheel_speed_difference=expected_turns <= turn_rates.keys() and
                  all((rate > 0 if side == 'left' else rate < 0) for side, rate in turn_rates.items()))
    checks = {key: bool(value) for key, value in checks.items()}
    report = dict(passed=all(checks.values()), checks=checks, samples=len(a), nominal_speed_m_s=cruise,
                  start_station_m=float(station[0]), end_station_m=float(station[-1]),
                  end_station_error_m=float(endpoint_error), encoder_stop_m=float(b['s_hat'][-1]),
                  max_lateral_m=float(np.max(abs(lateral))), lateral_limit_m=float(lateral_limit),
                  max_yaw_error_rad=float(np.max(abs(yaw_error))), max_scan_error_rad=float(scan_error),
                  max_roll_rad=float(np.max(abs(a['roll']))), max_pitch_rad=float(np.max(abs(a['pitch']))),
                  max_parking_speed_m_s=float(physical_park), reverse_displacement_m=float(reverse),
                  slip_p99_m_s=float(slip_p99), max_slip_m_s=float(slip[peak]),
                  max_slip_station_m=float(station[peak]), slip_p99_by_section=slip_sections,
                  samples_above_slip_limit=int(np.count_nonzero(slip > slip_limit)),
                  both_wheels_above_slip_limit=int(np.count_nonzero(np.min(slips, axis=0) > slip_limit)),
                  wheel_excess_m=wheel_excess, right_minus_left_speed_m_s=turn_rates,
                  measuring_wheel_height_error_m=float(height_error), measuring_slide_margin_m=float(slide_margin),
                  max_heave_m=float(heave), min_suspension_compression_m=float(np.min(compression)),
                  static_deflection_m=float(static), end_time_s=summary['end_s'])
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('diagnostics', type=Path)
    parser.add_argument('--report', type=Path)
    args = parser.parse_args()
    result = validate(args.diagnostics)
    payload = json.dumps(result, indent=2)
    if args.report:
        with args.report.open('x') as stream:
            stream.write(payload + '\n')
    print(payload)
    return 0 if result['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
