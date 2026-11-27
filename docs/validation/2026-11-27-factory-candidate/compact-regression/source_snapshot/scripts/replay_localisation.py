"""Replay Letian's schema-v1 JSONL data against a corresponding fixed map."""

import argparse
import json
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import numpy as np
from localisation import GridMap, GridMarkov, relative_motion


def replay(log_path, map_path, output_path, initial_pose, angle_convention, heading_bins=36):
    if output_path.resolve() in (log_path.resolve(), map_path.resolve()):
        raise ValueError("Output must not overwrite the input log or map")
    grid = GridMap.load(map_path)
    estimator = GridMarkov(grid, heading_bins=heading_bins)
    estimator.initialise(initial_pose)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    count = 0
    with log_path.open(encoding="utf-8") as source, output_path.open("x", encoding="utf-8") as target:
        metadata = json.loads(next(source))
        if metadata.get("type") != "metadata" or metadata.get("schema_version") != 1:
            raise ValueError("Expected Letian's schema-v1 metadata on the first line")
        if metadata.get("distance_unit") != "m" or metadata.get("angle_unit") != "rad":
            raise ValueError("Expected metres and radians")
        lidar = metadata["lidar"]
        if lidar["number_of_layers"] != 1:
            raise ValueError("Replay supports one planar LiDAR layer")
        n, fov = lidar["horizontal_resolution"], lidar["field_of_view_rad"]
        if n < 2 or not (0 < fov <= 2 * math.pi):
            raise ValueError("Invalid LiDAR geometry")
        if angle_convention == "bin-centres":
            angles = fov / 2 - (np.arange(n) + .5) * fov / n
        elif angle_convention == "endpoints":
            angles = np.linspace(fov / 2, -fov / 2, n)
        else:
            raise ValueError("Explicit angle convention required")
        mount = lidar["mount_translation_m"]
        rotation = lidar["mount_rotation_axis_angle"]
        if rotation[3] != 0 and not np.allclose(rotation[:3], (0, 0, 1)):
            raise ValueError("Only a planar sensor mount is supported")
        sensor_pose = (mount[0], mount[1], rotation[3])
        target.write(json.dumps({"type": "metadata", "frame": grid.frame,
                                 "map": str(map_path), "source_log": str(log_path),
                                 "initial_pose_at_first_sample": initial_pose,
                                 "angle_convention": angle_convention,
                                 "heading_bins": heading_bins}) + "\n")
        previous, last_filter_odom, last_time = None, None, -math.inf
        for line_number, line in enumerate(source, 2):
            sample = json.loads(line)
            if sample.get("type") != "sample":
                continue
            stamp = sample["simulation_time_s"]
            if not math.isfinite(stamp) or stamp <= last_time:
                raise ValueError(f"Non-increasing timestamp at line {line_number}")
            last_time = stamp
            pose = sample["odometry"]
            odom = (pose["x_m"], pose["y_m"], pose["theta_rad"])
            if not np.isfinite(odom).all():
                raise ValueError(f"Invalid odometry at line {line_number}")
            ranges = sample["lidar_ranges_m"]
            if len(ranges) != n:
                raise ValueError(f"Wrong scan length at line {line_number}")
            motion = (0, 0, 0) if last_filter_odom is None else relative_motion(last_filter_odom, odom)
            # Avoid treating repeated stationary scans as independent evidence.
            update = previous is None or math.hypot(*motion[:2]) >= .06 or abs(motion[2]) >= .05
            if update:
                estimator.predict(*motion)
                estimator.correct(ranges, angles, lidar["min_range_m"], lidar["max_range_m"], sensor_pose)
                last_filter_odom = odom
                target.write(json.dumps({"type": "estimate", "simulation_time_s": stamp,
                                         "pose": estimator.estimate(), **estimator.last_update}) + "\n")
                count += 1
            previous = odom
    return count


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--log", type=Path, required=True)
    parser.add_argument("--map", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--initial-pose", nargs=3, type=float, required=True, metavar=("X", "Y", "YAW"))
    parser.add_argument("--angle-convention", choices=("bin-centres", "endpoints"), required=True,
                        help="Validate with a wall first; legacy logs do not record exact ray angles")
    parser.add_argument("--heading-bins", type=int, default=36)
    args = parser.parse_args()
    count = replay(args.log, args.map, args.output, args.initial_pose, args.angle_convention, args.heading_bins)
    print(f"Wrote {count} motion-gated estimates to {args.output}")


if __name__ == "__main__":
    main()
