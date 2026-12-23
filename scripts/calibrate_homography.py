#!/usr/bin/env python3
"""Interactively calculate a camera-image to overhead-image homography.

Pick the same four points on the flat road in each image, in the same order.
The resulting matrix maps camera pixels to pixels in the overhead image.
"""

import argparse
from pathlib import Path
import sys

import cv2
import numpy as np


POINT_COUNT = 4
DEFAULT_MATRIX_OUT = Path(__file__).resolve().parents[1] / "data/calibration/H.txt"


def fit_for_display(image: np.ndarray, max_width: int, max_height: int):
    height, width = image.shape[:2]
    scale = min(1.0, max_width / width, max_height / height)
    display_size = (max(1, round(width * scale)), max(1, round(height * scale)))
    if scale == 1.0:
        display = image.copy()
    else:
        display = cv2.resize(image, display_size, interpolation=cv2.INTER_AREA)
    return display, scale


def select_four_points(
    image: np.ndarray,
    title: str,
    max_width: int,
    max_height: int,
) -> np.ndarray:
    display, scale = fit_for_display(image, max_width, max_height)
    selected = []
    window = title

    def redraw():
        canvas = display.copy()
        instructions = "Click 4 matching road-plane points; Enter=accept, r=reset, Esc=quit"
        cv2.putText(
            canvas,
            instructions,
            (12, 26),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (0, 255, 255),
            1,
            cv2.LINE_AA,
        )
        for index, (x, y) in enumerate(selected, start=1):
            px, py = round(x * scale), round(y * scale)
            cv2.circle(canvas, (px, py), 6, (0, 0, 255), -1)
            cv2.putText(
                canvas,
                str(index),
                (px + 8, py - 8),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (0, 0, 255),
                2,
                cv2.LINE_AA,
            )
        cv2.imshow(window, canvas)

    def on_mouse(event, x, y, _flags, _userdata):
        if event == cv2.EVENT_LBUTTONDOWN and len(selected) < POINT_COUNT:
            selected.append((x / scale, y / scale))
            redraw()

    cv2.namedWindow(window, cv2.WINDOW_AUTOSIZE)
    cv2.setMouseCallback(window, on_mouse)
    redraw()

    try:
        while True:
            key = cv2.waitKey(20) & 0xFF
            if key == 27:
                raise RuntimeError("Point selection cancelled")
            if key == ord("r"):
                selected.clear()
                redraw()
            if key in (10, 13) and len(selected) == POINT_COUNT:
                points = np.asarray(selected, dtype=np.float32)
                contour = np.round(points).astype(np.int32).reshape((-1, 1, 2))
                if not cv2.isContourConvex(contour):
                    selected.clear()
                    print(
                        f"{title}: points must go around the quadrilateral in order; "
                        "selection cleared.",
                        file=sys.stderr,
                    )
                    redraw()
                    continue
                if abs(cv2.contourArea(contour)) < 10.0:
                    selected.clear()
                    print(f"{title}: points are too close together; selection cleared.", file=sys.stderr)
                    redraw()
                    continue
                return points
    finally:
        cv2.destroyWindow(window)


def image_corners(image: np.ndarray) -> np.ndarray:
    height, width = image.shape[:2]
    return np.float32(
        [
            [0, 0],
            [width - 1, 0],
            [width - 1, height - 1],
            [0, height - 1],
        ]
    )


def python_matrix(matrix: np.ndarray) -> str:
    rows = [
        "    [" + ", ".join(f"{value:.12g}" for value in row) + "],"
        for row in matrix
    ]
    return "H = np.array([\n" + "\n".join(rows) + "\n], dtype=np.float64)\n"


def main():
    parser = argparse.ArgumentParser(
        description=(
            "Calculate a homography mapping a camera image onto a top-down "
            "reference image. Both images must show the same flat road area."
        )
    )
    parser.add_argument("camera_image", type=Path, help="Camera frame, e.g. data/calibration/camera.png")
    parser.add_argument("top_image", type=Path, help="Overhead reference, e.g. top.png")
    parser.add_argument(
        "--mode",
        type=int,
        choices=(0, 1),
        default=0,
        help="0: click corresponding points; 1: use the four image corners",
    )
    parser.add_argument(
        "--matrix-out",
        type=Path,
        default=DEFAULT_MATRIX_OUT,
        help=f"Python file to save the matrix (default: {DEFAULT_MATRIX_OUT})",
    )
    parser.add_argument("--warp-out", type=Path, help="Optional file to save the warped camera frame")
    parser.add_argument("--max-width", type=int, default=1200, help="Maximum preview width")
    parser.add_argument("--max-height", type=int, default=850, help="Maximum preview height")
    args = parser.parse_args()

    camera = cv2.imread(str(args.camera_image), cv2.IMREAD_COLOR)
    overhead = cv2.imread(str(args.top_image), cv2.IMREAD_COLOR)
    if camera is None:
        parser.error(f"cannot read camera image: {args.camera_image}")
    if overhead is None:
        parser.error(f"cannot read overhead image: {args.top_image}")

    camera_height, camera_width = camera.shape[:2]
    if overhead.shape[:2] != camera.shape[:2]:
        original_size = (overhead.shape[1], overhead.shape[0])
        overhead = cv2.resize(
            overhead,
            (camera_width, camera_height),
            interpolation=cv2.INTER_LINEAR,
        )
        print(
            f"Resized overhead image from {original_size[0]}x{original_size[1]} "
            f"to {camera_width}x{camera_height}."
        )

    if args.mode == 0:
        try:
            print(
                "Camera image: select four road-plane points in order, "
                "for example far-left, far-right, near-right, near-left."
            )
            camera_points = select_four_points(
                camera, "Camera image: select 4 points", args.max_width, args.max_height
            )
            print(
                "Overhead image: click those exact same physical points "
                "in the same order."
            )
            overhead_points = select_four_points(
                overhead, "Overhead image: select matching 4 points", args.max_width, args.max_height
            )
        except RuntimeError as error:
            print(error, file=sys.stderr)
            return 1
    else:
        camera_points = image_corners(camera)
        overhead_points = image_corners(overhead)
        print("Mode 1: using each image's corners in order: TL, TR, BR, BL.")
        print(
            "This maps the whole camera image to the whole overhead image; "
            "it is geometrically meaningful only when both show the same road area."
        )

    matrix = cv2.getPerspectiveTransform(camera_points, overhead_points)
    if not np.isfinite(matrix).all() or abs(np.linalg.det(matrix)) < 1e-12:
        print("Could not calculate a valid homography from these points.", file=sys.stderr)
        return 1

    out_height, out_width = overhead.shape[:2]
    warped = cv2.warpPerspective(camera, matrix, (out_width, out_height))

    np.set_printoptions(precision=10, suppress=True)
    print("\nCamera-image -> overhead-image homography:")
    matrix_code = python_matrix(matrix)
    print(matrix_code)
    print(
        "\nApply with: cv2.warpPerspective(camera_frame, H, "
        f"({out_width}, {out_height}))"
    )

    try:
        args.matrix_out.write_text(matrix_code, encoding="utf-8")
    except OSError as error:
        print(f"Could not write matrix to {args.matrix_out}: {error}", file=sys.stderr)
        return 1
    print(f"Saved Python matrix to {args.matrix_out}")
    if args.warp_out:
        if not cv2.imwrite(str(args.warp_out), warped):
            print(f"Could not write warped image: {args.warp_out}", file=sys.stderr)
            return 1
        print(f"Saved warped image to {args.warp_out}")

    preview, _ = fit_for_display(warped, args.max_width, args.max_height)
    cv2.imshow("Warped camera frame", preview)
    cv2.waitKey(0)
    cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
