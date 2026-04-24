from __future__ import annotations

from pathlib import Path


def normalize_capture_interval(capture_interval_sec: float) -> float:
    return max(capture_interval_sec, 0.0)


def should_capture_frame(
    last_capture_time_sec: float | None,
    current_time_sec: float,
    capture_interval_sec: float,
) -> bool:
    normalized_interval = normalize_capture_interval(capture_interval_sec)
    if last_capture_time_sec is None:
        return True
    if normalized_interval == 0.0:
        return True
    return (current_time_sec - last_capture_time_sec) >= normalized_interval


def sanitize_label_for_path(label: str) -> str:
    sanitized = ''.join(
        character
        if character.isalnum() or character in {'-', '_'}
        else '_'
        for character in label.strip()
    )
    sanitized = sanitized.strip('_')
    if not sanitized:
        return 'unlabeled'
    return sanitized


def normalize_image_extension(image_format: str) -> str:
    normalized = image_format.strip().lower().lstrip('.')
    if not normalized:
        return 'png'
    return normalized


def build_capture_filename(
    filename_prefix: str,
    timestamp_ns: int,
    image_format: str,
) -> str:
    extension = normalize_image_extension(image_format)
    return f'{filename_prefix}_{timestamp_ns}.{extension}'


def build_relative_capture_path(
    label: str,
    filename: str,
    use_environment_subdirs: bool,
) -> Path:
    if not use_environment_subdirs:
        return Path(filename)
    return Path(sanitize_label_for_path(label)) / filename
