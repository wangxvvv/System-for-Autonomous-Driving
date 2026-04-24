from __future__ import annotations

from dataclasses import dataclass
from typing import Iterable


DEFAULT_ENVIRONMENT_LABEL = 'road'
STOP_OBJECT_LABEL = 'stop_object'
SLOW_OBJECT_LABEL = 'slow_object'
SUPPORTED_ENVIRONMENT_LABELS = {
    DEFAULT_ENVIRONMENT_LABEL,
    STOP_OBJECT_LABEL,
    SLOW_OBJECT_LABEL,
}
MOCK_DETECTOR_MODE = 'mock'
YOLO_DETECTOR_MODE = 'yolo'
SUPPORTED_DETECTOR_MODES = {
    MOCK_DETECTOR_MODE,
    YOLO_DETECTOR_MODE,
}


@dataclass(frozen=True)
class DetectionCandidate:
    class_name: str
    confidence: float
    bbox_xyxy: tuple[int, int, int, int] | None = None


@dataclass(frozen=True)
class TemporalLabelState:
    candidate_label: str = DEFAULT_ENVIRONMENT_LABEL
    candidate_count: int = 0
    published_label: str = DEFAULT_ENVIRONMENT_LABEL


def normalize_environment_label(label: str) -> str:
    normalized_label = label.strip()
    if not normalized_label:
        return DEFAULT_ENVIRONMENT_LABEL
    return normalized_label


def normalize_detector_mode(mode: str) -> str:
    normalized_mode = mode.strip().lower()
    if normalized_mode not in SUPPORTED_DETECTOR_MODES:
        return MOCK_DETECTOR_MODE
    return normalized_mode


def normalize_class_name(name: str) -> str:
    return name.strip().lower()


def should_run_inference(
    last_inference_time_sec: float | None,
    now_sec: float,
    max_inference_fps: float,
) -> bool:
    capped_fps = max(max_inference_fps, 0.0)
    if capped_fps <= 0.0:
        return True
    if last_inference_time_sec is None:
        return True
    min_interval_sec = 1.0 / capped_fps
    return now_sec - last_inference_time_sec >= min_interval_sec


def map_output_label(
    label: str,
    default_label: str = DEFAULT_ENVIRONMENT_LABEL,
    stop_label: str = STOP_OBJECT_LABEL,
    slow_label: str = SLOW_OBJECT_LABEL,
) -> str:
    normalized_label = normalize_environment_label(label)
    normalized_default_label = normalize_environment_label(default_label)
    normalized_stop_label = normalize_environment_label(stop_label)
    normalized_slow_label = normalize_environment_label(slow_label)

    if normalized_label == DEFAULT_ENVIRONMENT_LABEL:
        return normalized_default_label
    if normalized_label == STOP_OBJECT_LABEL:
        return normalized_stop_label
    if normalized_label == SLOW_OBJECT_LABEL:
        return normalized_slow_label
    if normalized_label in {
        normalized_default_label,
        normalized_stop_label,
        normalized_slow_label,
    }:
        return normalized_label
    return normalized_default_label


def resolve_detection_label(
    candidates: Iterable[DetectionCandidate],
    stop_class_name: str,
    slow_class_name: str,
    confidence_threshold: float,
) -> str:
    normalized_stop_class_name = normalize_class_name(stop_class_name)
    normalized_slow_class_name = normalize_class_name(slow_class_name)
    min_confidence = max(confidence_threshold, 0.0)
    saw_slow_object = False

    for candidate in candidates:
        if candidate.confidence < min_confidence:
            continue

        normalized_class_name = normalize_class_name(candidate.class_name)
        if normalized_class_name == normalized_stop_class_name:
            return STOP_OBJECT_LABEL
        if normalized_class_name == normalized_slow_class_name:
            saw_slow_object = True

    if saw_slow_object:
        return SLOW_OBJECT_LABEL
    return DEFAULT_ENVIRONMENT_LABEL


def update_temporal_label_state(
    previous_state: TemporalLabelState,
    observed_label: str,
    min_confirmed_frames: int,
) -> TemporalLabelState:
    normalized_label = normalize_environment_label(observed_label)
    required_frames = max(min_confirmed_frames, 1)

    if normalized_label == DEFAULT_ENVIRONMENT_LABEL:
        return TemporalLabelState()

    if previous_state.candidate_label == normalized_label:
        candidate_count = previous_state.candidate_count + 1
    else:
        candidate_count = 1

    published_label = previous_state.published_label
    if candidate_count >= required_frames:
        published_label = normalized_label

    return TemporalLabelState(
        candidate_label=normalized_label,
        candidate_count=candidate_count,
        published_label=published_label,
    )


def format_detection_status(
    detector_mode: str,
    observed_label: str,
    published_label: str,
    temporal_state: TemporalLabelState,
    min_confirmed_frames: int,
    candidates: Iterable[DetectionCandidate],
    inference_state: str = 'live',
    inference_age_ms: float | None = None,
) -> str:
    required_frames = max(min_confirmed_frames, 1)
    candidate_summaries = [
        f'{candidate.class_name}:{candidate.confidence:.2f}'
        for candidate in candidates
    ]
    raw_candidates = (
        ','.join(candidate_summaries)
        if candidate_summaries
        else 'none'
    )
    age_text = 'na'
    if inference_age_ms is not None:
        age_text = f'{max(inference_age_ms, 0.0):.0f}'
    return (
        f'mode={detector_mode} '
        f'inference={inference_state} '
        f'inference_age_ms={age_text} '
        f'observed={observed_label} '
        f'published={published_label} '
        f'candidate_label={temporal_state.candidate_label} '
        f'candidate_count={temporal_state.candidate_count}/{required_frames} '
        f'raw={raw_candidates}'
    )
