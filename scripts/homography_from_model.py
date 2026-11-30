#!/usr/bin/env python3
"""Derive a camera-to-ground-plane bird's-eye homography from the rover model.

The camera pose is read from robocar_params.yaml. Intrinsics come from the
configured horizontal FOV, or optionally from a ROS camera-calibration YAML.
The destination image uses rover coordinates: forward is up, rover-left is
left. The road is assumed to be the z=0 plane in base_footprint.
"""

import argparse
from pathlib import Path
import sys

import cv2
import numpy as np
import yaml


DEFAULT_PARAMS = (
    Path(__file__).resolve().parents[1]
    / "src/robocar_description/config/robocar_params.yaml"
)


def vector3(value, name):
    if isinstance(value, str):
        result = np.fromstring(value, sep=" ", dtype=np.float64)
    else:
        result = np.asarray(value, dtype=np.float64)
    if result.shape != (3,) or not np.isfinite(result).all():
        raise ValueError(f"{name} must contain three finite values")
    return result


def rotation_from_rpy(roll, pitch, yaw):
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def load_camera_intrinsics(params, camera_info_path):
    if camera_info_path is not None:
        with camera_info_path.open("r", encoding="utf-8") as stream:
            info = yaml.safe_load(stream)
        width = int(info.get("image_width", info.get("width")))
        height = int(info.get("image_height", info.get("height")))
        matrix = info.get("camera_matrix", info.get("K", info.get("k")))
        if isinstance(matrix, dict):
            matrix = matrix["data"]
        matrix = np.asarray(matrix, dtype=np.float64).reshape(3, 3)
        if width <= 0 or height <= 0 or matrix[0, 0] <= 0 or matrix[1, 1] <= 0:
            raise ValueError("camera calibration YAML has invalid dimensions or focal lengths")
        return matrix, (width, height), "camera calibration YAML"

    width = int(params["camera_width"])
    height = int(params["camera_height"])
    hfov = float(params["camera_hfov_rad"])
    if width <= 0 or height <= 0 or not 0.0 < hfov < np.pi:
        raise ValueError("camera dimensions and horizontal FOV in params YAML are invalid")
    focal = width / (2.0 * np.tan(hfov / 2.0))
    matrix = np.array(
        [
            [focal, 0.0, (width - 1.0) / 2.0],
            [0.0, focal, (height - 1.0) / 2.0],
            [0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )
    return matrix, (width, height), "horizontal FOV in robocar_params.yaml (square pixels assumed)"


def normalized(matrix):
    scale = matrix[2, 2]
    if abs(scale) < 1e-12:
        scale = np.linalg.norm(matrix)
    if not np.isfinite(scale) or abs(scale) < 1e-12:
        raise ValueError("computed homography is singular")
    return matrix / scale


def derive_homography(params, intrinsics, source_size, output_size, pixels_per_metre):
    camera_xyz = vector3(params["camera_xyz"], "camera_xyz")
    camera_rpy = vector3(params["camera_rpy"], "camera_rpy")
    wheel_radius = float(params["wheel_radius"])
    if wheel_radius <= 0.0:
        raise ValueError("wheel_radius must be positive")

    # camera_xyz/rpy are relative to base_link; base_link is wheel_radius
    # above base_footprint. The optical frame is fixed by the URDF joint.
    translation_base_optical = camera_xyz + np.array([0.0, 0.0, wheel_radius])
    roll, pitch, yaw = camera_rpy
    rotation_base_camera_link = rotation_from_rpy(roll, pitch, yaw)
    rotation_camera_link_optical = rotation_from_rpy(-np.pi / 2.0, 0.0, -np.pi / 2.0)
    rotation_base_optical = rotation_base_camera_link @ rotation_camera_link_optical

    # For a road point [X, Y, 0] in base_footprint:
    # p_camera = R.T @ ([X, Y, 0] - camera_translation).
    ground_to_camera = rotation_base_optical.T @ np.column_stack(
        (
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            -translation_base_optical,
        )
    )
    ground_to_image = intrinsics @ ground_to_camera

    source_width, source_height = source_size
    intrinsic_width, intrinsic_height = params["intrinsic_size"]
    scale_to_source = np.diag(
        [source_width / intrinsic_width, source_height / intrinsic_height, 1.0]
    )
    ground_to_source_image = scale_to_source @ ground_to_image

    output_width, output_height = output_size
    # u = centre - ppm*Y; v = bottom - ppm*X.
    ground_to_bev = np.array(
        [
            [0.0, -pixels_per_metre, (output_width - 1.0) / 2.0],
            [-pixels_per_metre, 0.0, output_height - 1.0],
            [0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )
    return normalized(ground_to_bev @ np.linalg.inv(ground_to_source_image))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--params", type=Path, default=DEFAULT_PARAMS, help="robocar_params.yaml")
    parser.add_argument(
        "--camera-info",
        type=Path,
        help="optional ROS camera-calibration YAML; otherwise use camera_hfov_rad",
    )
    parser.add_argument("--width", type=int, default=640, help="bird's-eye output width in pixels")
    parser.add_argument("--height", type=int, default=480, help="bird's-eye output height in pixels")
    parser.add_argument(
        "--pixels-per-metre", type=float, default=160.0, help="bird's-eye scale"
    )
    parser.add_argument("--matrix-out", type=Path, help="save the 3x3 camera-to-BEV matrix")
    parser.add_argument("--frame", type=Path, help="optional camera frame to warp")
    parser.add_argument("--warp-out", type=Path, help="save the warped frame; requires --frame")
    args = parser.parse_args()

    if args.width <= 0 or args.height <= 0 or args.pixels_per_metre <= 0.0:
        parser.error("output dimensions and pixels-per-metre must be positive")
    if args.warp_out and not args.frame:
        parser.error("--warp-out requires --frame")

    try:
        with args.params.open("r", encoding="utf-8") as stream:
            params = yaml.safe_load(stream)
        intrinsics, intrinsic_size, intrinsic_source = load_camera_intrinsics(
            params, args.camera_info
        )
        params["intrinsic_size"] = intrinsic_size

        source_size = intrinsic_size
        frame = None
        if args.frame:
            frame = cv2.imread(str(args.frame), cv2.IMREAD_COLOR)
            if frame is None:
                raise ValueError(f"cannot read camera frame: {args.frame}")
            source_size = (frame.shape[1], frame.shape[0])
            expected_aspect = intrinsic_size[0] / intrinsic_size[1]
            actual_aspect = source_size[0] / source_size[1]
            if abs(actual_aspect / expected_aspect - 1.0) > 0.01:
                print(
                    "WARNING: frame and calibration aspect ratios differ by more than 1%; "
                    "the script assumes the frame was resized, not cropped.",
                    file=sys.stderr,
                )

        matrix = derive_homography(
            params,
            intrinsics,
            source_size,
            (args.width, args.height),
            args.pixels_per_metre,
        )
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError, np.linalg.LinAlgError) as error:
        parser.error(str(error))

    np.set_printoptions(precision=10, suppress=True)
    print(f"Intrinsics source: {intrinsic_source}")
    print(f"Camera image size: {source_size[0]}x{source_size[1]}")
    print(
        f"BEV: {args.width}x{args.height}, {args.pixels_per_metre:g} pixels/m "
        f"({args.width / args.pixels_per_metre:.2f} m wide, "
        f"{args.height / args.pixels_per_metre:.2f} m long)"
    )
    print("\nH_CAMERA_TO_BEV = np.array(")
    print(matrix)
    print(", dtype=np.float64)")

    if args.matrix_out:
        np.savetxt(args.matrix_out, matrix, fmt="%.12g")
        print(f"Saved matrix to {args.matrix_out}")
    if args.warp_out:
        warped = cv2.warpPerspective(
            frame,
            matrix,
            (args.width, args.height),
            flags=cv2.INTER_LINEAR,
        )
        if not cv2.imwrite(str(args.warp_out), warped):
            parser.error(f"could not write warped image: {args.warp_out}")
        print(f"Saved warped frame to {args.warp_out}")

    print(
        "\nThe matrix maps pixels to a rover-relative flat ground plane: "
        "forward goes toward the top, rover-left toward image-left."
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
