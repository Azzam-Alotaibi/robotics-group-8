import argparse
from datetime import datetime
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from slam.io import plot_run, replay, save_run


def main():
    parser = argparse.ArgumentParser(description='Build a 2D SLAM map from a Pioneer sensor recording.')
    parser.add_argument('--log', type=Path, default=ROOT / 'data/samples/robot_data_20261107_112336_922703.jsonl')
    parser.add_argument('--output', type=Path)
    parser.add_argument('--resolution', type=float, default=0.1)
    parser.add_argument('--angle-convention', choices=('webots', 'endpoints'), default='webots')
    parser.add_argument('--no-loop-closure', action='store_true')
    parser.add_argument('--show', action='store_true')
    args = parser.parse_args()
    output = args.output or ROOT / 'logs' / ('slam_' + datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    if output.exists():
        parser.error(f'Output directory already exists: {output}')
    slam = replay(args.log, args.angle_convention, not args.no_loop_closure)
    summary = save_run(slam, output, args.resolution, source=args.log)
    plot_run(output, show=args.show)
    print(f"Processed {summary['samples']} scans, {summary['keyframes']} keyframes, "
          f"{summary['constraints']['loop']} loop closures, "
          f"{summary['odometry_only_keyframes']} odometry-only keyframes.")
    print(f'Map, trajectory, graph, uncertainty and plot saved to {output}')


if __name__ == '__main__':
    main()
