from pathlib import Path

from smart_car_detection.dataset_capture_logic import (
    build_capture_filename,
    build_relative_capture_path,
    normalize_capture_interval,
    normalize_image_extension,
    sanitize_label_for_path,
    should_capture_frame,
)


def test_normalize_capture_interval_clamps_negative_values():
    assert normalize_capture_interval(-1.0) == 0.0


def test_should_capture_frame_allows_first_capture():
    assert should_capture_frame(None, 10.0, 1.0) is True


def test_should_capture_frame_respects_interval():
    assert should_capture_frame(1.0, 1.5, 1.0) is False
    assert should_capture_frame(1.0, 2.0, 1.0) is True


def test_sanitize_label_for_path_replaces_non_path_characters():
    assert sanitize_label_for_path('slow zone / left') == 'slow_zone___left'


def test_normalize_image_extension_defaults_to_png():
    assert normalize_image_extension('') == 'png'
    assert normalize_image_extension('.JPG') == 'jpg'


def test_build_capture_filename_uses_extension_and_timestamp():
    filename = build_capture_filename('frame', 123456789, '.png')

    assert filename == 'frame_123456789.png'


def test_build_relative_capture_path_uses_label_subdir_when_enabled():
    relative_path = build_relative_capture_path(
        label='stop sign',
        filename='frame_1.png',
        use_environment_subdirs=True,
    )

    assert relative_path == Path('stop_sign') / 'frame_1.png'


def test_build_relative_capture_path_returns_filename_when_disabled():
    relative_path = build_relative_capture_path(
        label='road',
        filename='frame_1.png',
        use_environment_subdirs=False,
    )

    assert relative_path == Path('frame_1.png')
