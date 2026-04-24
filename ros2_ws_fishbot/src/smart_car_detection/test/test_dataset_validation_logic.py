from pathlib import Path

from smart_car_detection.dataset_validation_logic import (
    ValidationRecord,
    build_validation_summary,
    format_validation_summary,
    infer_expected_label,
)


def test_infer_expected_label_from_relative_subdirectory():
    label = infer_expected_label(
        image_path=Path('/tmp/dataset/slow_object/frame_001.png'),
        dataset_root=Path('/tmp/dataset'),
        supported_labels=['road', 'stop_object', 'slow_object'],
    )

    assert label == 'slow_object'


def test_infer_expected_label_returns_none_without_label_subdirectory():
    label = infer_expected_label(
        image_path=Path('/tmp/dataset/misc/frame_001.png'),
        dataset_root=Path('/tmp/dataset'),
        supported_labels=['road', 'stop_object', 'slow_object'],
    )

    assert label is None


def test_build_validation_summary_tracks_accuracy_and_confusion():
    summary = build_validation_summary(
        records=[
            ValidationRecord(
                image_path='a.png',
                expected_label='road',
                predicted_label='road',
            ),
            ValidationRecord(
                image_path='b.png',
                expected_label='stop_object',
                predicted_label='slow_object',
            ),
            ValidationRecord(
                image_path='c.png',
                expected_label=None,
                predicted_label='road',
            ),
        ],
        supported_labels=['road', 'stop_object', 'slow_object'],
    )

    assert summary.total_images == 3
    assert summary.labeled_images == 2
    assert summary.matched_images == 1
    assert summary.predicted_counts['road'] == 2
    assert summary.confusion_counts['stop_object']['slow_object'] == 1


def test_format_validation_summary_includes_key_metrics():
    summary = build_validation_summary(
        records=[
            ValidationRecord(
                image_path='a.png',
                expected_label='road',
                predicted_label='road',
            ),
            ValidationRecord(
                image_path='b.png',
                expected_label='stop_object',
                predicted_label='slow_object',
            ),
        ],
        supported_labels=['road', 'stop_object', 'slow_object'],
    )

    formatted_summary = format_validation_summary(summary)

    assert 'total_images=2' in formatted_summary
    assert 'accuracy=1/2 (50.0%)' in formatted_summary
    assert 'road -> road:1' in formatted_summary
    assert 'stop_object -> slow_object:1' in formatted_summary
