from __future__ import annotations

import argparse
import csv
from pathlib import Path
from typing import Any

import cv2

from smart_car_detection.dataset_validation_logic import (
    ValidationRecord,
    build_validation_summary,
    format_validation_summary,
    infer_expected_label,
)
from smart_car_detection.detection_logic import (
    DEFAULT_ENVIRONMENT_LABEL,
    DetectionCandidate,
    SLOW_OBJECT_LABEL,
    STOP_OBJECT_LABEL,
    map_output_label,
    normalize_class_name,
    normalize_environment_label,
    resolve_detection_label,
)


SUPPORTED_IMAGE_SUFFIXES = {
    '.bmp',
    '.jpeg',
    '.jpg',
    '.png',
    '.webp',
}


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            'Run a trained YOLO model on a dataset directory and print '
            'a validation summary before ROS integration.'
        )
    )
    parser.add_argument(
        '--model-path',
        required=True,
        help='Absolute path to the trained YOLO .pt file.',
    )
    parser.add_argument(
        '--image-dir',
        required=True,
        help='Root directory containing validation images.',
    )
    parser.add_argument(
        '--stop-class-name',
        required=True,
        help='YOLO class name that should map to the stop label.',
    )
    parser.add_argument(
        '--slow-class-name',
        required=True,
        help='YOLO class name that should map to the slow label.',
    )
    parser.add_argument(
        '--default-label',
        default=DEFAULT_ENVIRONMENT_LABEL,
        help='Published label used when no special object is detected.',
    )
    parser.add_argument(
        '--stop-label',
        default=STOP_OBJECT_LABEL,
        help='Published label used for stop detections.',
    )
    parser.add_argument(
        '--slow-label',
        default=SLOW_OBJECT_LABEL,
        help='Published label used for slow detections.',
    )
    parser.add_argument(
        '--confidence-threshold',
        type=float,
        default=0.5,
        help='Minimum confidence used when mapping detections to labels.',
    )
    parser.add_argument(
        '--max-images',
        type=int,
        default=0,
        help='Optional cap on the number of images to validate.',
    )
    parser.add_argument(
        '--report-csv',
        default='',
        help='Optional path to write a per-image CSV report.',
    )
    parser.add_argument(
        '--overlay-dir',
        default='',
        help=(
            'Optional directory to save annotated images. '
            'Only mismatches are exported by default.'
        ),
    )
    parser.add_argument(
        '--save-all-overlays',
        action='store_true',
        help='Save overlays for all images instead of only mismatches.',
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    model_path = Path(args.model_path).expanduser().resolve()
    image_dir = Path(args.image_dir).expanduser().resolve()
    report_csv_path = resolve_optional_path(args.report_csv)
    overlay_dir = resolve_optional_path(args.overlay_dir)

    if not model_path.is_file():
        raise FileNotFoundError(f'Model file not found: {model_path}')
    if not image_dir.is_dir():
        raise FileNotFoundError(f'Image directory not found: {image_dir}')

    yolo_model = load_yolo_model(model_path)
    image_paths = collect_image_paths(image_dir)
    if args.max_images > 0:
        image_paths = image_paths[: args.max_images]
    if not image_paths:
        raise RuntimeError(f'No images found under: {image_dir}')

    default_label = normalize_environment_label(args.default_label)
    stop_label = normalize_environment_label(args.stop_label)
    slow_label = normalize_environment_label(args.slow_label)
    supported_labels = [default_label, stop_label, slow_label]

    if report_csv_path is not None:
        report_csv_path.parent.mkdir(parents=True, exist_ok=True)
    if overlay_dir is not None:
        overlay_dir.mkdir(parents=True, exist_ok=True)

    records: list[ValidationRecord] = []
    for index, image_path in enumerate(image_paths, start=1):
        candidates = predict_candidates(yolo_model, image_path)
        internal_label = resolve_detection_label(
            candidates=candidates,
            stop_class_name=args.stop_class_name,
            slow_class_name=args.slow_class_name,
            confidence_threshold=args.confidence_threshold,
        )
        predicted_label = map_output_label(
            internal_label,
            default_label=default_label,
            stop_label=stop_label,
            slow_label=slow_label,
        )
        expected_label = infer_expected_label(
            image_path=image_path,
            dataset_root=image_dir,
            supported_labels=supported_labels,
        )
        record = ValidationRecord(
            image_path=str(image_path),
            predicted_label=predicted_label,
            expected_label=expected_label,
        )
        records.append(record)

        should_save_overlay = (
            overlay_dir is not None
            and (
                args.save_all_overlays
                or (
                    expected_label is not None
                    and predicted_label != expected_label
                )
            )
        )
        if should_save_overlay:
            save_overlay(
                image_path=image_path,
                dataset_root=image_dir,
                output_dir=overlay_dir,
                candidates=candidates,
                predicted_label=predicted_label,
                expected_label=expected_label,
            )

        if index % 50 == 0 or index == len(image_paths):
            print(
                f'processed={index}/{len(image_paths)} '
                f'last={image_path.name} '
                f'predicted={predicted_label} '
                f'expected={expected_label or "unknown"}'
            )

    summary = build_validation_summary(
        records=records,
        supported_labels=supported_labels,
    )
    print('')
    print(format_validation_summary(summary))

    if report_csv_path is not None:
        write_csv_report(report_csv_path, records)
        print(f'report_csv={report_csv_path}')
    if overlay_dir is not None:
        print(f'overlay_dir={overlay_dir}')


def resolve_optional_path(raw_path: str) -> Path | None:
    normalized_path = raw_path.strip()
    if not normalized_path:
        return None
    return Path(normalized_path).expanduser().resolve()


def load_yolo_model(model_path: Path):
    try:
        from ultralytics import YOLO
    except ImportError as exc:  # pragma: no cover - depends on local env
        raise RuntimeError(
            'ultralytics is not installed. '
            'Install it before running the validator.'
        ) from exc

    return YOLO(str(model_path))


def collect_image_paths(image_dir: Path) -> list[Path]:
    image_paths = [
        path
        for path in image_dir.rglob('*')
        if path.is_file() and path.suffix.lower() in SUPPORTED_IMAGE_SUFFIXES
    ]
    return sorted(image_paths)


def predict_candidates(
    yolo_model,
    image_path: Path,
) -> list[DetectionCandidate]:
    results = yolo_model.predict(
        source=str(image_path),
        conf=0.001,
        verbose=False,
    )
    if not results:
        return []

    result = results[0]
    boxes = getattr(result, 'boxes', None)
    if boxes is None:
        return []

    class_names = extract_class_names(result)
    xyxy_values = getattr(boxes, 'xyxy', [])
    confidence_values = getattr(boxes, 'conf', [])
    class_index_values = getattr(boxes, 'cls', [])
    box_count = min(
        len(xyxy_values),
        len(confidence_values),
        len(class_index_values),
    )

    candidates: list[DetectionCandidate] = []
    for index in range(box_count):
        class_index = int(
            round(float(extract_scalar(class_index_values[index])))
        )
        class_name = class_names.get(class_index, str(class_index))
        confidence = float(extract_scalar(confidence_values[index]))
        bbox_xyxy = extract_bbox(xyxy_values[index])
        candidates.append(
            DetectionCandidate(
                class_name=class_name,
                confidence=confidence,
                bbox_xyxy=bbox_xyxy,
            )
        )
    return candidates


def extract_class_names(result) -> dict[int, str]:
    raw_names = getattr(result, 'names', {})
    if isinstance(raw_names, dict):
        return {
            int(index): str(name)
            for index, name in raw_names.items()
        }
    if isinstance(raw_names, list):
        return {
            index: str(name)
            for index, name in enumerate(raw_names)
        }
    return {}


def extract_bbox(value: Any) -> tuple[int, int, int, int] | None:
    current_value = value
    if hasattr(current_value, 'tolist'):
        current_value = current_value.tolist()
    while (
        isinstance(current_value, list)
        and len(current_value) == 1
        and isinstance(current_value[0], list)
    ):
        current_value = current_value[0]
    if not isinstance(current_value, list) or len(current_value) != 4:
        return None

    return tuple(
        int(round(float(extract_scalar(component))))
        for component in current_value
    )


def extract_scalar(value: Any) -> Any:
    current_value = value
    if hasattr(current_value, 'tolist'):
        current_value = current_value.tolist()
    while isinstance(current_value, list):
        if not current_value:
            return 0.0
        current_value = current_value[0]
    if hasattr(current_value, 'item'):
        return current_value.item()
    return current_value


def save_overlay(
    image_path: Path,
    dataset_root: Path,
    output_dir: Path,
    candidates: list[DetectionCandidate],
    predicted_label: str,
    expected_label: str | None,
) -> None:
    frame = cv2.imread(str(image_path))
    if frame is None:
        return

    for candidate in candidates:
        if candidate.bbox_xyxy is None:
            continue
        x1, y1, x2, y2 = candidate.bbox_xyxy
        color = select_box_color(candidate.class_name)
        cv2.rectangle(frame, (x1, y1), (x2, y2), color, 2)
        cv2.putText(
            frame,
            f'{candidate.class_name}:{candidate.confidence:.2f}',
            (x1, max(y1 - 10, 18)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            color,
            2,
            cv2.LINE_AA,
        )

    status_text = (
        f'predicted={predicted_label} '
        f'expected={expected_label or "unknown"}'
    )
    cv2.putText(
        frame,
        status_text,
        (12, 28),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.7,
        (255, 255, 255),
        2,
        cv2.LINE_AA,
    )

    relative_path = image_path.relative_to(dataset_root)
    output_path = output_dir / relative_path
    output_path.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(output_path), frame)


def select_box_color(class_name: str) -> tuple[int, int, int]:
    normalized_name = normalize_class_name(class_name)
    if 'stop' in normalized_name:
        return (0, 0, 255)
    if 'slow' in normalized_name:
        return (0, 215, 255)
    return (0, 255, 0)


def write_csv_report(
    report_csv_path: Path,
    records: list[ValidationRecord],
) -> None:
    with report_csv_path.open('w', newline='', encoding='utf-8') as csv_file:
        writer = csv.writer(csv_file)
        writer.writerow(
            [
                'image_path',
                'expected_label',
                'predicted_label',
            ]
        )
        for record in records:
            writer.writerow(
                [
                    record.image_path,
                    record.expected_label or '',
                    record.predicted_label,
                ]
            )


if __name__ == '__main__':
    main()
