#!/usr/bin/env python3
"""Запустить фиксированный PR09 baseline и посчитать метрики без сети."""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
from pathlib import Path
from typing import Any


def load_json(path: Path) -> dict[str, Any]:
    value = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(value, dict):
        raise ValueError(f"ожидался JSON-объект: {path}")
    return value


def netpbm_tokens(path: Path) -> list[str]:
    tokens: list[str] = []
    for line in path.read_text(encoding="ascii").splitlines():
        tokens.extend(line.split("#", 1)[0].split())
    return tokens


def load_ppm(path: Path) -> tuple[int, int, list[tuple[int, int, int]]]:
    tokens = netpbm_tokens(path)
    if len(tokens) < 4 or tokens[0] != "P3":
        raise ValueError(f"поддерживается только текстовый PPM P3: {path}")
    width, height, maximum = map(int, tokens[1:4])
    values = list(map(int, tokens[4:]))
    if width <= 0 or height <= 0 or maximum != 255 or len(values) != width * height * 3:
        raise ValueError(f"неверный размер PPM: {path}")
    if any(value < 0 or value > maximum for value in values):
        raise ValueError(f"канал PPM вне диапазона 0..255: {path}")
    pixels = [tuple(values[index:index + 3]) for index in range(0, len(values), 3)]
    return width, height, pixels  # type: ignore[return-value]


def load_pgm(path: Path) -> tuple[int, int, list[int]]:
    tokens = netpbm_tokens(path)
    if len(tokens) < 4 or tokens[0] != "P2":
        raise ValueError(f"поддерживается только текстовый PGM P2: {path}")
    width, height, maximum = map(int, tokens[1:4])
    values = list(map(int, tokens[4:]))
    if width <= 0 or height <= 0 or maximum <= 0 or len(values) != width * height:
        raise ValueError(f"неверный размер PGM: {path}")
    if any(value < 0 or value > maximum for value in values):
        raise ValueError(f"глубина PGM вне объявленного диапазона: {path}")
    return width, height, values


def detect(path: Path, config: dict[str, Any]) -> list[list[int]]:
    if config.get("channel_order") != "rgb":
        raise ValueError("baseline принимает только RGB; проверьте channel_order")
    width, height, pixels = load_ppm(path)
    red_min = int(config["red_min"])
    green_max = int(config["green_max"])
    blue_max = int(config["blue_max"])
    mask = {
        index
        for index, (red, green, blue) in enumerate(pixels)
        if red >= red_min and green <= green_max and blue <= blue_max
    }
    components: list[list[int]] = []
    while mask:
        stack = [mask.pop()]
        component: list[int] = []
        while stack:
            index = stack.pop()
            component.append(index)
            x, y = index % width, index // width
            for nx, ny in ((x - 1, y), (x + 1, y), (x, y - 1), (x, y + 1)):
                neighbour = ny * width + nx
                if 0 <= nx < width and 0 <= ny < height and neighbour in mask:
                    mask.remove(neighbour)
                    stack.append(neighbour)
        if len(component) >= int(config["min_area_px"]):
            components.append(component)
    boxes = []
    for component in components:
        xs = [index % width for index in component]
        ys = [index // width for index in component]
        boxes.append([min(xs), min(ys), max(xs) - min(xs) + 1, max(ys) - min(ys) + 1])
    return sorted(boxes)


def iou(first: list[int], second: list[int]) -> float:
    ax1, ay1, aw, ah = first
    bx1, by1, bw, bh = second
    ax2, ay2 = ax1 + aw, ay1 + ah
    bx2, by2 = bx1 + bw, by1 + bh
    intersection = max(0, min(ax2, bx2) - max(ax1, bx1)) * max(0, min(ay2, by2) - max(ay1, by1))
    union = aw * ah + bw * bh - intersection
    return intersection / union if union else 0.0


def position_from_depth(
    box: list[int], depth_path: Path, calibration: dict[str, Any]
) -> dict[str, float | str]:
    frame = str(calibration["frame_id"])
    intrinsics = {name: float(calibration[name]) for name in ("fx", "fy", "cx", "cy", "depth_scale_m")}
    if not all(math.isfinite(value) for value in intrinsics.values()):
        raise ValueError("калибровка должна содержать конечные числа")
    if intrinsics["fx"] <= 0 or intrinsics["fy"] <= 0 or intrinsics["depth_scale_m"] <= 0:
        raise ValueError("fx, fy и depth_scale_m должны быть положительными")
    if not depth_path.is_file():
        return {"status": "unknown", "reason": "missing_depth", "frame_id": frame}
    width, height, depth = load_pgm(depth_path)
    if width != int(calibration["width"]) or height != int(calibration["height"]):
        raise ValueError("размер глубины не совпадает с калибровкой")
    if (len(box) != 4 or box[0] < 0 or box[1] < 0 or box[2] <= 0 or box[3] <= 0
            or box[0] + box[2] > width or box[1] + box[3] > height):
        raise ValueError("bbox выходит за границы совмещённой карты глубины")
    u, v = box[0] + box[2] // 2, box[1] + box[3] // 2
    raw_depth = depth[v * width + u]
    if raw_depth == 0:
        return {"status": "unknown", "reason": "zero_depth", "frame_id": frame}
    z = raw_depth * intrinsics["depth_scale_m"]
    if not math.isfinite(z) or z <= 0:
        return {"status": "unknown", "reason": "invalid_depth", "frame_id": frame}
    return {
        "status": "ok",
        "frame_id": frame,
        "x_m": round((u - intrinsics["cx"]) * z / intrinsics["fx"], 6),
        "y_m": round((v - intrinsics["cy"]) * z / intrinsics["fy"], 6),
        "z_m": round(z, 6),
    }


def fixture_sha256(fixture: Path, dataset: dict[str, Any]) -> str:
    """Hash file names and contents, including labels excluded from test."""
    paths = {"dataset.json", str(dataset["calibration"]), str(dataset["detector"]),
             str(dataset["split_contract"])}
    for sample in dataset["samples"]:
        paths.update(str(sample[key]) for key in ("image", "depth", "annotation"))
    digest = hashlib.sha256()
    for name in sorted(paths):
        digest.update(name.encode("utf-8") + b"\0")
        digest.update(hashlib.sha256((fixture / name).read_bytes()).digest())
    return digest.hexdigest()


def split_issues(
    manifest: dict[str, Any],
    samples: dict[str, dict[str, Any]],
    split_contract: dict[str, Any],
) -> list[str]:
    calibration = manifest.get("calibration")
    test = manifest.get("test")
    if not isinstance(calibration, list) or not isinstance(test, list):
        return ["calibration и test должны быть массивами ID"]
    calibration_ids = [str(item) for item in calibration]
    test_ids = [str(item) for item in test]
    issues: list[str] = []
    all_ids = set(samples)
    if len(calibration_ids) < 2 or len(test_ids) < 2:
        issues.append("каждая часть должна содержать не менее двух кадров")
    if len(set(calibration_ids)) != len(calibration_ids) or len(set(test_ids)) != len(test_ids):
        issues.append("ID внутри части не должны повторяться")
    if set(calibration_ids) & set(test_ids):
        issues.append("один кадр встречается в calibration и test")
    if set(calibration_ids) | set(test_ids) != all_ids:
        issues.append("каждый кадр набора должен входить ровно в одну часть")
    unknown = (set(calibration_ids) | set(test_ids)) - all_ids
    if unknown:
        issues.append("неизвестные ID: " + ", ".join(sorted(unknown)))
        return issues

    if split_contract.get("schema_version") != 1:
        return issues + ["неизменяемый контракт разбиения должен иметь schema_version=1"]
    group_field = split_contract.get("group_field")
    expected_calibration = split_contract.get("calibration_groups")
    expected_test = split_contract.get("test_groups")
    if not isinstance(group_field, str) or not group_field:
        return issues + ["в неизменяемом контракте отсутствует group_field"]
    if not isinstance(expected_calibration, list) or not isinstance(expected_test, list):
        return issues + ["группы неизменяемого контракта должны быть массивами"]
    if any(group_field not in sample for sample in samples.values()):
        return issues + [f"поле группировки {group_field} отсутствует в dataset"]

    expected_calibration_groups = set(map(str, expected_calibration))
    expected_test_groups = set(map(str, expected_test))
    dataset_groups = {str(sample[group_field]) for sample in samples.values()}
    if expected_calibration_groups & expected_test_groups:
        return issues + ["группы неизменяемого контракта пересекаются"]
    if expected_calibration_groups | expected_test_groups != dataset_groups:
        return issues + ["неизменяемый контракт не покрывает все группы dataset"]

    calibration_groups = {str(samples[item][group_field]) for item in calibration_ids}
    test_groups = {str(samples[item][group_field]) for item in test_ids}
    if calibration_groups & test_groups:
        issues.append(f"{group_field} пересекаются между calibration и test")
    if calibration_groups != expected_calibration_groups:
        issues.append("calibration не соответствует неизменяемому контракту групп")
    if test_groups != expected_test_groups:
        issues.append("test не соответствует неизменяемому контракту групп")

    published_rule = manifest.get("split_rule")
    canonical_rule = {
        "group_field": group_field,
        "calibration_groups": list(expected_calibration),
        "test_groups": list(expected_test),
    }
    if published_rule != canonical_rule:
        issues.append("split_rule изменён и не совпадает с неизменяемым контрактом fixture")
    return issues


def evaluate(fixture: Path, manifest_path: Path) -> dict[str, Any]:
    dataset = load_json(fixture / "dataset.json")
    manifest = load_json(manifest_path)
    split_contract = load_json(fixture / str(dataset["split_contract"]))
    if manifest.get("dataset_id") != dataset.get("dataset_id"):
        raise ValueError("dataset_id манифеста не совпадает с fixture")
    sample_map = {str(sample["id"]): sample for sample in dataset["samples"]}
    issues = split_issues(manifest, sample_map, split_contract)
    detector = load_json(fixture / str(dataset["detector"]))
    calibration = load_json(fixture / str(dataset["calibration"]))
    threshold = float(detector["iou_threshold"])
    true_positive = false_positive = false_negative = 0
    matched_ious: list[float] = []
    predictions: list[dict[str, Any]] = []

    for sample_id in map(str, manifest.get("test", [])):
        if sample_id not in sample_map:
            continue
        sample = sample_map[sample_id]
        predicted = detect(fixture / str(sample["image"]), detector)
        annotation = load_json(fixture / str(sample["annotation"]))
        expected = [list(map(int, item["bbox_xywh"])) for item in annotation["objects"]]
        remaining = set(range(len(expected)))
        sample_predictions = []
        for box in predicted:
            candidates = [(iou(box, expected[index]), index) for index in remaining]
            best_iou, best_index = max(candidates, default=(0.0, -1))
            matched = best_iou >= threshold
            if matched:
                true_positive += 1
                remaining.remove(best_index)
                matched_ious.append(best_iou)
            else:
                false_positive += 1
            sample_predictions.append({
                "label": "cone",
                "bbox_xywh": box,
                "matched": matched,
                "iou": round(best_iou, 6),
                "position": position_from_depth(box, fixture / str(sample["depth"]), calibration),
            })
        false_negative += len(remaining)
        predictions.append({"sample_id": sample_id, "objects": sample_predictions})

    precision = true_positive / (true_positive + false_positive) if true_positive + false_positive else 0.0
    recall = true_positive / (true_positive + false_negative) if true_positive + false_negative else 0.0
    f1 = 2 * precision * recall / (precision + recall) if precision + recall else 0.0
    return {
        "schema_version": 1,
        "dataset_id": dataset["dataset_id"],
        "fixture_sha256": fixture_sha256(fixture, dataset),
        "manifest_sha256": hashlib.sha256(manifest_path.read_bytes()).hexdigest(),
        "detector_id": detector["model_id"],
        "split_valid": not issues,
        "split_issues": issues,
        "test_samples": list(map(str, manifest.get("test", []))),
        "metric_scope": "2d_detections; mean_iou over matched true positives only",
        "metrics": {
            "true_positive": true_positive,
            "false_positive": false_positive,
            "false_negative": false_negative,
            "precision": round(precision, 6),
            "recall": round(recall, 6),
            "f1": round(f1, 6),
            "mean_iou": round(sum(matched_ious) / len(matched_ious), 6) if matched_ious else 0.0,
        },
        "predictions": predictions,
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fixture", required=True, type=Path)
    parser.add_argument("--manifest", required=True, type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--allow-leak", action="store_true")
    args = parser.parse_args(argv)
    try:
        result = evaluate(args.fixture.resolve(), args.manifest.resolve())
    except (OSError, ValueError, KeyError, TypeError, json.JSONDecodeError) as error:
        print(f"Ошибка оценки: {error}", file=sys.stderr)
        return 2
    text = json.dumps(result, ensure_ascii=False, sort_keys=True, indent=2) + "\n"
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(text, encoding="utf-8")
    else:
        print(text, end="")
    if result["split_issues"] and not args.allow_leak:
        print(
            "Разбиение содержит утечку или нарушает неизменяемый контракт; "
            "подробности сохранены в отчёте",
            file=sys.stderr,
        )
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
