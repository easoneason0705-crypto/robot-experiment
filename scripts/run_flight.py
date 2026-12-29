import argparse
import json
import sys
from pathlib import Path

if __package__ in (None, ''):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from envs.frozen_lake_env import BoundarySampler, MAPS, WEIGHTED_CELL_COSTS, weighted_entry_cost


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument('--backend', choices=('mock', 'real'), default='mock')
    parser.add_argument('--mode', choices=('deterministic', 'stochastic', 'weighted'), default='deterministic')
    parser.add_argument('--algo', choices=('q_learning', 'sarsa', 'expected_sarsa', 'value_iteration'), default='q_learning')
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--save-gif')
    parser.add_argument('--port', default='COM5')
    parser.add_argument('--step-cm', type=int, default=50)
    parser.add_argument('--settle-sec', type=float, default=3)
    parser.add_argument('--speed-cms', '--speed', dest='speed_cms', type=int, default=30)
    parser.add_argument('--takeoff-cm', type=int, default=80)
    parser.add_argument('--tag-map')
    parser.add_argument('--seed', type=int, default=42)
    parser.add_argument('--boundary', choices=('hold', 'resample'), default='hold')
    parser.add_argument('--map-size', type=int, choices=MAPS, default=4)
    parser.add_argument('--step-x-cm', type=int, help='Left/right distance; defaults to --step-cm')
    parser.add_argument('--step-y-cm', type=int, help='Forward/back distance; defaults to --step-cm')
    parser.add_argument('--yaw-correct', action='store_true', help='Correct heading after each move')
    parser.add_argument('--yaw-threshold', type=float, default=5.0, help='Heading error in degrees')
    parser.add_argument('--yaw-sign', type=int, choices=(-1, 1), default=1)
    parser.add_argument('--control-mode', choices=('relative', 'arrive'), default='relative')
    parser.add_argument('--location-calibration', type=Path, help='JSON from calibrate_loc.py')
    parser.add_argument('--arrive-tolerance-cm', type=float, default=8.0)
    parser.add_argument('--arrive-timeout-sec', type=float, default=12.0)
    parser.add_argument('--min-battery-v', type=float, help='Pack voltage at or below which flight is aborted')
    parser.add_argument('--max-steps', type=int, default=100, help='Land after at most this many grid moves')
    args = parser.parse_args(argv)
    if not 1 <= args.max_steps <= 100:
        parser.error('--max-steps must be between 1 and 100')
    if args.headless:
        import matplotlib
        matplotlib.use('Agg')

    from drone.controller import FlightAbort, MockDroneController, SerialDroneController
    from drone.location_calibration import LocationCalibration
    from scripts.train import CLASSES, ROOT, artifact_prefix
    from viz.realtime_viz import ACTION_LABELS, RealtimeViz

    size = args.map_size
    grid_map = MAPS[size]
    prefix = artifact_prefix(size)
    agent = CLASSES[args.algo]().load(ROOT / 'artifacts/models' / f'{prefix}{args.mode}_{args.algo}.npy')
    if agent.q.shape != (size**2, 4):
        parser.error('model shape does not match map size')

    try:
        if args.backend == 'mock' and args.control_mode == 'relative':
            controller = MockDroneController(grid_size=size)
        else:
            calibration = None
            min_battery_v = args.min_battery_v
            options = {}
            if args.control_mode == 'arrive':
                if args.location_calibration is None:
                    parser.error('arrive control requires --location-calibration')
                calibration = LocationCalibration.load(args.location_calibration)
                if args.backend == 'mock':
                    from drone.simulated_serial import SimulatedSerial

                    def simulated_port(*_, **__):
                        return SimulatedSerial(calibration.translation, movement_rotation=calibration.rotation)

                    options['serial_factory'] = simulated_port
                    if min_battery_v is None:
                        min_battery_v = 3.5
            controller = SerialDroneController(
                grid_size=size, port=args.port, step_cm=args.step_cm, settle_sec=args.settle_sec,
                speed_cms=args.speed_cms, takeoff_cm=args.takeoff_cm,
                tag_map=json.loads(Path(args.tag_map).read_text(encoding='utf-8')) if args.tag_map else {},
                step_x_cm=args.step_x_cm, step_y_cm=args.step_y_cm, yaw_correct=args.yaw_correct,
                yaw_threshold_deg=args.yaw_threshold, yaw_sign=args.yaw_sign, control_mode=args.control_mode,
                calibration=calibration, min_battery_v=min_battery_v,
                arrive_timeout_sec=args.arrive_timeout_sec, arrive_tolerance_cm=args.arrive_tolerance_cm,
                **options,
            )
    except (ValueError, OSError) as error:
        parser.error(str(error))

    sampler = BoundarySampler(args.seed, grid_size=size)
    costs = WEIGHTED_CELL_COSTS if args.mode == 'weighted' else None
    viewer = RealtimeViz(args.headless, grid_size=size, grid_map=grid_map, weighted_costs=costs)
    status_for = {'G': 'goal', 'H': 'hole'}
    path = [0]
    source = 'Trajectory'
    tag_hits = 0
    exit_code = 0
    try:
        controller.connect()
        controller.takeoff()
        state, source = controller.get_position()
        path[0] = state
        row, col = divmod(state, size)
        status = status_for.get(grid_map[row][col], 'flying')
        viewer.update(path, source=source, status=status)
        for step in range(1, args.max_steps + 1):
            if status != 'flying':
                break
            sampler.sync(state)
            intended = agent.choose_action(state)
            actual, _ = sampler.sample(intended, args.mode == 'stochastic', args.boundary)
            slipped = sampler.sampled_action != intended
            controller.move_grid(actual)
            state, source = controller.get_position()
            path.append(state)
            tag_hits += source == 'AprilTag'
            row, col = divmod(state, size)
            status = status_for.get(grid_map[row][col], 'step limit' if step == args.max_steps else 'flying')
            print(f'Step {step:03d} | Intended: {ACTION_LABELS[intended][0]} -> Actual: {ACTION_LABELS[actual][0]}'
                  f'{" [SLIP]" if slipped else ""} | Pos: ({row},{col}) [{state}] | Source: {source} '
                  f'| Status: {status.upper()}', flush=True)
            viewer.update(path, intended, actual, source, status, slipped=slipped)
    except FlightAbort as error:
        viewer.update(path, source=source, status='aborted', abort_reason=str(error))
        exit_code = 2
    except KeyboardInterrupt:
        print('Interrupted; landing')
    finally:
        try:
            controller.land()
        finally:
            controller.shutdown()
        if viewer.frames:
            viewer.save(args.save_gif or ROOT / 'artifacts/figures' / f'{prefix}demo_{args.mode}.png')

    steps = len(path) - 1
    print('Final state:', path[-1], 'steps:', steps)
    print(f'AprilTag hits: {tag_hits}/{steps} ({tag_hits/steps if steps else 0:.1%})')
    if costs is not None:
        total = sum(weighted_entry_cost(state, costs) for state in path[1:])
        print(f'Cumulative cost: {total:.2f}')
    return exit_code


if __name__ == '__main__':
    sys.exit(main())
