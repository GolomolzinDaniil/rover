"""Fit 9x6 inner corners at 640x480. Write a candidate only, never install it."""
import argparse
from pathlib import Path

import cv2
import numpy as np
import yaml


def matrix(values):
    return dict(rows=values.shape[0], cols=values.shape[1], data=values.ravel().tolist())


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('frames', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--square-mm', type=float, default=25.)
    args = parser.parse_args()
    if not 0 < args.square_mm < 1000:
        parser.error('Check square size')
    grid = np.zeros((54, 3), np.float32)
    grid[:, :2] = np.mgrid[:9, :6].T.reshape(-1, 2) * args.square_mm / 1000
    views = []
    for path in sorted(args.frames.iterdir()):
        if path.suffix.lower() not in ('.png', '.jpg', '.jpeg'):
            continue
        gray = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
        if gray is None or gray.shape != (480, 640):
            parser.error(f'Expected 640x480: {path}')
        ok, corners = cv2.findChessboardCornersSB(gray, (9, 6), cv2.CALIB_CB_NORMALIZE_IMAGE)
        if not ok:
            print('No complete board', path)
            continue
        if any(np.mean(np.linalg.norm(corners - old, axis=2)) < 8 for _, old in views):
            continue
        views.append((path, corners))
    if len(views) < 15:
        parser.error(f'Found {len(views)} distinct boards. Capture at least 15, preferably 25–30.')
    rms, k, d, rotations, translations = cv2.calibrateCamera(
        [grid] * len(views), [pts for _, pts in views], (640, 480), None, None)
    if not np.isfinite(rms) or not np.isfinite(k).all() or not np.isfinite(d).all():
        parser.error('Calibration diverged')
    print(f'RMS {rms:.3f} pixels across {len(views)} views')
    args.output.mkdir(parents=True, exist_ok=False)
    for i, ((path, pts), rotation, translation) in enumerate(zip(views, rotations, translations)):
        projected, _ = cv2.projectPoints(grid, rotation, translation, k, d)
        print(path.name, 'RMS px', round(cv2.norm(pts, projected) / np.sqrt(len(grid)), 3))
        raw = cv2.imread(str(path))
        if not cv2.imwrite(str(args.output / f'comparison-{i}.png'),
                           np.hstack((raw, cv2.undistort(raw, k, d)))):
            raise OSError(args.output)
    info = dict(image_width=640, image_height=480, camera_name='global_shutter_camera:_global_s',
                distortion_model='plumb_bob', camera_matrix=matrix(k),
                distortion_coefficients=matrix(d), rectification_matrix=matrix(np.eye(3)),
                projection_matrix=matrix(np.column_stack((k, np.zeros(3)))))
    (args.output / 'camera.yaml').write_text(yaml.safe_dump(info, sort_keys=False))


if __name__ == '__main__':
    main()
