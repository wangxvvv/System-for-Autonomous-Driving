from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Iterable

from smart_car_detection.detection_logic import normalize_environment_label


@dataclass(frozen=True)
class ValidationRecord:
    image_path: str
    predicted_label: str
    expected_label: str | None = None


@dataclass(frozen=True)
class ValidationSummary:
    total_images: int
    labeled_images: int
    matched_images: int
    predicted_counts: dict[str, int]
    expected_counts: dict[str, int]
    confusion_counts: dict[str, dict[str, int]]


def infer_expected_label(
    image_path: Path,
    dataset_root: Path,
    supported_labels: Iterable[str],
) -> str | None:
    normalized_supported_labels = {
        normalize_environment_label(label)
        for label in supported_labels
    }
    relative_path = image_path
    if image_path.is_absolute():
        try:
            relative_path = image_path.relative_to(dataset_root)
        except ValueError:
            relative_path = image_path

    for part in relative_path.parts[:-1]:
        normalized_part = normalize_environment_label(part)
        if normalized_part in normalized_supported_labels:
            return normalized_part
    return None


def build_validation_summary(
    records: Iterable[ValidationRecord],
    supported_labels: Iterable[str],
) -> ValidationSummary:
    normalized_supported_labels = [
        normalize_environment_label(label)
        for label in supported_labels
    ]
    predicted_counts = {
        label: 0 for label in normalized_supported_labels
    }
    expected_counts = {
        label: 0 for label in normalized_supported_labels
    }
    confusion_counts = {
        expected_label: {
            predicted_label: 0
            for predicted_label in normalized_supported_labels
        }
        for expected_label in normalized_supported_labels
    }

    total_images = 0
    labeled_images = 0
    matched_images = 0
    for record in records:
        total_images += 1
        if record.predicted_label not in predicted_counts:
            predicted_counts[record.predicted_label] = 0
        predicted_counts[record.predicted_label] += 1

        if record.expected_label is None:
            continue

        labeled_images += 1
        if record.expected_label not in expected_counts:
            expected_counts[record.expected_label] = 0
        expected_counts[record.expected_label] += 1

        expected_confusion = confusion_counts.setdefault(
            record.expected_label,
            {},
        )
        if record.predicted_label not in expected_confusion:
            expected_confusion[record.predicted_label] = 0
        expected_confusion[record.predicted_label] += 1

        if record.predicted_label == record.expected_label:
            matched_images += 1

    return ValidationSummary(
        total_images=total_images,
        labeled_images=labeled_images,
        matched_images=matched_images,
        predicted_counts=predicted_counts,
        expected_counts=expected_counts,
        confusion_counts=confusion_counts,
    )


def format_validation_summary(
    summary: ValidationSummary,
) -> str:
    lines = [
        f'total_images={summary.total_images}',
        f'labeled_images={summary.labeled_images}',
    ]

    if summary.labeled_images > 0:
        accuracy = summary.matched_images / summary.labeled_images
        lines.append(
            f'accuracy={summary.matched_images}/'
            f'{summary.labeled_images} ({accuracy:.1%})'
        )
    else:
        lines.append('accuracy=unavailable')

    predicted_summary = ', '.join(
        f'{label}:{count}'
        for label, count in sorted(summary.predicted_counts.items())
    )
    lines.append(f'predicted_counts={predicted_summary}')

    expected_summary = ', '.join(
        f'{label}:{count}'
        for label, count in sorted(summary.expected_counts.items())
        if count > 0
    )
    lines.append(
        'expected_counts='
        f'{expected_summary if expected_summary else "none"}'
    )

    if summary.labeled_images > 0:
        lines.append('confusion=')
        for expected_label in sorted(summary.confusion_counts):
            row = summary.confusion_counts[expected_label]
            row_total = sum(row.values())
            if row_total == 0:
                continue
            row_summary = ', '.join(
                f'{predicted_label}:{count}'
                for predicted_label, count in sorted(row.items())
                if count > 0
            )
            lines.append(f'  {expected_label} -> {row_summary}')

    return '\n'.join(lines)
