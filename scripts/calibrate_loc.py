"""Fit three matched points without spinning the motors. Coordinates are in cm."""

import argparse
import sys
import time
from pathlib import Path

import numpy as np

if __package__ in (None, ''):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from drone.location_calibration import LocationCalibration


def sample_position(parser):
    previous = parser.get_fh0c_base()
    deadline = time.monotonic() + 5
    samples = []
    while time.monotonic() < deadline:
        frame = parser.get_fh0c_base()
        if frame is not None and frame is not previous:
            previous = frame
            samples.append(frame.loc)
            if len(samples) == 5:
                break
        time.sleep(.05)
    if len(samples) < 5:
        raise ValueError('timed out waiting for five fresh position frames')
    center = np.median(samples, axis=0)
    if np.linalg.norm(samples - center, axis=1).max() > 3:
        raise ValueError('position moved by more than 3 cm; hold still and repeat the calibration')
    return center


def capture_points(port, local_points):
    from sdk.SerialThread import SerialThread

    st = SerialThread(port)
    try:
        st.send().vision_mode(3)
        samples = []
        for index, (x, y, z) in enumerate(local_points, 1):
            input(f'Point {index}: place the stationary drone at local ({x:g}, {y:g}, {z:g}) cm, '
                  'then press Enter to sample ')
            point = sample_position(st.thead_local_read.rdp)
            print(f'Global coordinate (cm): {point.tolist()}', flush=True)
            samples.append(point)
        return samples
    finally:
        st.shutdown()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--local-point', nargs=3, type=float, action='append', required=True,
                        metavar=('X', 'Y', 'Z'), help='grid reference coordinate; repeat three times')
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--global-point', nargs=3, type=float, action='append',
                        metavar=('X', 'Y', 'Z'), help='corresponding global point; repeat three times')
    source.add_argument('--port', help='sample position from the connected drone with motors off')
    parser.add_argument('--max-residual-cm', type=float, default=3.0)
    parser.add_argument('--output', type=Path, default=Path('location_calibration.json'))
    args = parser.parse_args(argv)
    if len(args.local_point) != 3 or (args.global_point is not None and len(args.global_point) != 3):
        parser.error('supply exactly three coordinates per frame in matching order')
    try:
        global_points = args.global_point
        if args.port:
            global_points = capture_points(args.port, args.local_point)
        calibration = LocationCalibration.fit(args.local_point, global_points, args.max_residual_cm)
        calibration.save(args.output)
    except (OSError, ValueError, EOFError) as error:
        parser.exit(2, f'Calibration failed: {error}\n')
    except KeyboardInterrupt:
        parser.exit(130, 'Calibration interrupted\n')
    print(f'RMS residual {calibration.rms_error_cm:.2f} cm | max residual '
          f'{calibration.max_error_cm:.2f} cm | orthogonality error '
          f'{calibration.orthogonality_error:.3g} | saved {args.output}')


if __name__ == '__main__':
    main()
