from smart_car_detection.detection_logic import (
    DEFAULT_ENVIRONMENT_LABEL,
    DetectionCandidate,
    MOCK_DETECTOR_MODE,
    SLOW_OBJECT_LABEL,
    STOP_OBJECT_LABEL,
    TemporalLabelState,
    format_detection_status,
    normalize_detector_mode,
    resolve_detection_label,
    should_run_inference,
    update_temporal_label_state,
)


def test_resolve_detection_label_prioritizes_stop_object():
    label = resolve_detection_label(
        candidates=[
            DetectionCandidate(class_name='slow_marker', confidence=0.91),
            DetectionCandidate(class_name='stop_marker', confidence=0.88),
        ],
        stop_class_name='stop_marker',
        slow_class_name='slow_marker',
        confidence_threshold=0.5,
    )

    assert label == STOP_OBJECT_LABEL


def test_resolve_detection_label_ignores_low_confidence_candidates():
    label = resolve_detection_label(
        candidates=[
            DetectionCandidate(class_name='stop_marker', confidence=0.49),
            DetectionCandidate(class_name='slow_marker', confidence=0.45),
        ],
        stop_class_name='stop_marker',
        slow_class_name='slow_marker',
        confidence_threshold=0.5,
    )

    assert label == DEFAULT_ENVIRONMENT_LABEL


def test_update_temporal_label_state_requires_consecutive_frames():
    first_state = update_temporal_label_state(
        previous_state=TemporalLabelState(),
        observed_label=STOP_OBJECT_LABEL,
        min_confirmed_frames=2,
    )
    second_state = update_temporal_label_state(
        previous_state=first_state,
        observed_label=STOP_OBJECT_LABEL,
        min_confirmed_frames=2,
    )

    assert first_state.published_label == DEFAULT_ENVIRONMENT_LABEL
    assert second_state.published_label == STOP_OBJECT_LABEL


def test_update_temporal_label_state_clears_immediately_on_road():
    confirmed_state = TemporalLabelState(
        candidate_label=SLOW_OBJECT_LABEL,
        candidate_count=2,
        published_label=SLOW_OBJECT_LABEL,
    )
    cleared_state = update_temporal_label_state(
        previous_state=confirmed_state,
        observed_label=DEFAULT_ENVIRONMENT_LABEL,
        min_confirmed_frames=2,
    )

    assert cleared_state == TemporalLabelState()


def test_normalize_detector_mode_falls_back_to_mock():
    assert normalize_detector_mode('invalid') == MOCK_DETECTOR_MODE


def test_should_run_inference_respects_rate_limit():
    assert not should_run_inference(
        last_inference_time_sec=1.0,
        now_sec=1.1,
        max_inference_fps=5.0,
    )
    assert should_run_inference(
        last_inference_time_sec=1.0,
        now_sec=1.21,
        max_inference_fps=5.0,
    )


def test_format_detection_status_includes_confirmation_progress():
    status = format_detection_status(
        detector_mode='yolo',
        observed_label=STOP_OBJECT_LABEL,
        published_label=DEFAULT_ENVIRONMENT_LABEL,
        temporal_state=TemporalLabelState(
            candidate_label=STOP_OBJECT_LABEL,
            candidate_count=1,
            published_label=DEFAULT_ENVIRONMENT_LABEL,
        ),
        min_confirmed_frames=2,
        candidates=[
            DetectionCandidate(class_name='stop_marker', confidence=0.91),
            DetectionCandidate(class_name='slow_marker', confidence=0.74),
        ],
        inference_state='throttled',
        inference_age_ms=120.0,
    )

    assert 'mode=yolo' in status
    assert 'inference=throttled' in status
    assert 'inference_age_ms=120' in status
    assert 'observed=stop_object' in status
    assert 'published=road' in status
    assert 'candidate_count=1/2' in status
    assert 'raw=stop_marker:0.91,slow_marker:0.74' in status
