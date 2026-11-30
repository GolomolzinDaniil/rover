#!/usr/bin/env python3
"""Run the pinned relative-depth model on RGB, or verify a recorded run offline."""

import argparse
from datetime import datetime, timezone
import hashlib
import importlib.metadata
import json
import math
from pathlib import Path
import platform
import sys
import time


MODEL_ID = 'depth-anything/Depth-Anything-V2-Small-hf'
REVISION = '5426e4f0f36572d16453bbda7a8389317b1bef99'


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def replay(directory):
    report = json.loads((directory / 'report.json').read_text())
    if report.get('kind') != 'depth_model_inference' or report.get('unit') is not None:
        raise ValueError('Ожидается запись относительной глубины без метрических единиц')
    if report.get('model_id') != MODEL_ID or report.get('revision') != REVISION:
        raise ValueError('Запись относится к другой модели или ревизии')
    for name in ['input.png', 'relative-inverse-depth.npy', 'relative-inverse-depth.png', 'samples.json']:
        if sha256(directory / name) != report['artifacts_sha256'][name]:
            raise ValueError('Не совпал SHA-256: ' + name)
    print(json.dumps({'mode': 'replay_without_inference', 'model_id': report['model_id'],
                      'revision': report['revision'], 'unit': None,
                      'input_size': report['input_size'],
                      'inference_s': report['inference_s'],
                      'semantics': report['semantics']}, ensure_ascii=False, indent=2))
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--image', type=Path)
    parser.add_argument('--output', type=Path, help='New result directory')
    parser.add_argument('--cache-dir', type=Path)
    parser.add_argument('--offline', action='store_true', help='Read already downloaded weights only')
    parser.add_argument('--threads', type=int, default=4)
    parser.add_argument('--replay', type=Path, help='Check recorded artifacts without ML dependencies or network')
    args = parser.parse_args(argv)
    if args.replay:
        return replay(args.replay)
    if not args.image or not args.output:
        raise ValueError('Нужны --image и новый --output; для записи без модели используйте --replay')
    if args.output.exists() or not 1 <= args.threads <= 32:
        raise ValueError('Каталог output должен быть новым; threads — от 1 до 32')
    # Imports are intentionally local: offline replay needs only standard Python.
    try:
        import numpy as np
        from PIL import Image, ImageOps
        import torch
        from transformers import AutoImageProcessor, AutoModelForDepthEstimation
    except ImportError as error:
        raise ValueError('Для inference нужны torch, transformers, Pillow и numpy; см. README опыта') from error

    torch.set_num_threads(args.threads)
    with Image.open(args.image) as source:
        image = ImageOps.exif_transpose(source).convert('RGB')
    if image.width < 32 or image.height < 32 or image.width * image.height > 4_000_000:
        raise ValueError('Используйте RGB-кадр от 32 px по каждой стороне до 4 MP')
    load_options = {'revision': REVISION, 'local_files_only': args.offline,
                    'trust_remote_code': False}
    if args.cache_dir:
        load_options['cache_dir'] = str(args.cache_dir)
    processor = AutoImageProcessor.from_pretrained(MODEL_ID, use_fast=False, **load_options)
    model = AutoModelForDepthEstimation.from_pretrained(
        MODEL_ID, use_safetensors=True, **load_options).to('cpu').eval()
    if model.config.depth_estimation_type != 'relative':
        raise ValueError('Этот опыт поддерживает только relative checkpoint')
    inputs = processor(images=image, return_tensors='pt')
    started = time.perf_counter()
    with torch.inference_mode():
        output = model(**inputs)
        resized = torch.nn.functional.interpolate(
            output.predicted_depth.unsqueeze(1), size=(image.height, image.width),
            mode='bicubic', align_corners=False).squeeze()
    inference_s = time.perf_counter() - started
    values = resized.cpu().numpy().astype(np.float32)
    if values.shape != (image.height, image.width) or not np.isfinite(values).all():
        raise ValueError('Модель не вернула конечную карту нужного размера')
    low, high = float(values.min()), float(values.max())
    if not math.isfinite(high - low) or high <= low:
        raise ValueError('Карта вырождена; min-max визуализация не определена')
    normalized = np.clip((values - low) / (high - low), 0, 1)
    # Dense prediction is preserved as float32. PNG is a display-only normalization.
    args.output.mkdir(parents=True)
    image.save(args.output / 'input.png')
    np.save(args.output / 'relative-inverse-depth.npy', values, allow_pickle=False)
    Image.fromarray(np.rint(normalized * 255).astype(np.uint8)).save(
        args.output / 'relative-inverse-depth.png')
    columns, rows = 40, 30
    xs = [min(image.width - 1, int((i + 0.5) * image.width / columns)) for i in range(columns)]
    ys = [min(image.height - 1, int((i + 0.5) * image.height / rows)) for i in range(rows)]
    samples = {'columns': columns, 'rows': rows, 'x_pixels': xs, 'y_pixels': ys,
               'relative_inverse_depth': [[float(values[y, x]) for x in xs] for y in ys],
               'display_01': [[float(normalized[y, x]) for x in xs] for y in ys]}
    (args.output / 'samples.json').write_text(json.dumps(samples, indent=2) + '\n')
    names = ['input.png', 'relative-inverse-depth.npy', 'relative-inverse-depth.png', 'samples.json']
    report = {
        'version': 1, 'kind': 'depth_model_inference',
        'created_utc': datetime.now(timezone.utc).isoformat(),
        'model_id': MODEL_ID, 'revision': REVISION, 'device': 'cpu',
        'threads': args.threads, 'model_parameters': sum(p.numel() for p in model.parameters()),
        'input_name': args.image.name, 'source_image_sha256': sha256(args.image),
        'input_size': [image.width, image.height], 'processor_tensor_shape': list(inputs['pixel_values'].shape),
        'depth_estimation_type': 'relative', 'semantics': 'relative_inverse_depth; larger means nearer',
        'unit': None, 'metric_validation_performed': False,
        'inference_s': round(inference_s, 4), 'timing_includes': 'forward and resize; excludes model loading',
        'raw_min': low, 'raw_max': high,
        'visualization': 'per-image min-max, dark=farther, light=nearer; no meters',
        'python': platform.python_version(),
        'libraries': {name: importlib.metadata.version(name) for name in ['torch', 'transformers', 'numpy', 'Pillow']},
        'artifacts_sha256': {name: sha256(args.output / name) for name in names},
    }
    (args.output / 'report.json').write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n')
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except (ValueError, OSError, KeyError) as error:
        print(str(error), file=sys.stderr)
        raise SystemExit(2)
