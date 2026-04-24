"""Unit tests for the simplified lane_processing pipeline."""

import cv2
import numpy as np
import pytest

from smart_car_lane.lane_processing import (
    LANE_STATE_DOUBLE,
    LANE_STATE_LEFT_ONLY,
    LANE_STATE_LOST,
    LANE_STATE_RIGHT_ONLY,
    LaneDetectionConfig,
    build_lane_mask,
    detect_lane,
    detected_marker_count,
    normalize_kernel_size,
    normalize_lane_color_mode,
    smooth_value,
    update_tracking_stability,
)


FRAME_H = 240
FRAME_W = 320


def _base_config(**overrides) -> LaneDetectionConfig:
    params = dict(
        roi_start_ratio=0.40,
        lane_color_mode='white',
        lightness_threshold=150,
        grayscale_threshold=150,
        saturation_threshold=120,
        blur_kernel_size=3,
        morphology_kernel_size=3,
        scan_row_count=12,
        min_row_run_length_px=2,
        max_row_run_length_ratio=0.35,
        min_lane_width_ratio=0.15,
        max_lane_width_ratio=0.95,
        initial_lane_width_ratio=0.45,
        min_pair_row_count=2,
        allow_single_marker_inference=True,
    )
    params.update(overrides)
    return LaneDetectionConfig(**params)


def _draw_line(
    frame: np.ndarray,
    x_bottom: int,
    x_top: int,
    y_bottom: int,
    y_top: int,
    color=(255, 255, 255),
    thickness: int = 6,
) -> None:
    cv2.line(frame, (x_bottom, y_bottom), (x_top, y_top), color, thickness)


def _make_straight_lane_frame(
    lane_left_x: int = 60,
    lane_right_x: int = 260,
    bg: int = 40,
) -> np.ndarray:
    frame = np.full((FRAME_H, FRAME_W, 3), bg, dtype=np.uint8)
    y_bottom = FRAME_H - 1
    y_top = int(FRAME_H * 0.42)
    _draw_line(frame, lane_left_x, lane_left_x, y_bottom, y_top)
    _draw_line(frame, lane_right_x, lane_right_x, y_bottom, y_top)
    return frame


def _make_centered_lane_frame() -> np.ndarray:
    # Left at 60 and right at 260 → center at 160 = FRAME_W / 2.
    return _make_straight_lane_frame(lane_left_x=60, lane_right_x=260)


# ---------------------------------------------------------------------------
# normalize helpers
# ---------------------------------------------------------------------------


def test_normalize_kernel_size_forces_odd_and_positive() -> None:
    assert normalize_kernel_size(0) == 1
    assert normalize_kernel_size(1) == 1
    assert normalize_kernel_size(2) == 3
    assert normalize_kernel_size(5) == 5
    assert normalize_kernel_size(-3) == 1


def test_normalize_lane_color_mode_accepts_known_values() -> None:
    assert normalize_lane_color_mode('white') == 'white'
    assert normalize_lane_color_mode('YELLOW') == 'yellow'
    assert normalize_lane_color_mode('white_yellow') == 'white_yellow'
    assert normalize_lane_color_mode('bogus') == 'white'
    assert normalize_lane_color_mode(None) == 'white'


# ---------------------------------------------------------------------------
# build_lane_mask
# ---------------------------------------------------------------------------


def test_build_lane_mask_returns_binary_uint8() -> None:
    frame = _make_centered_lane_frame()
    config = _base_config()
    roi_start = int(FRAME_H * config.roi_start_ratio)
    mask = build_lane_mask(frame[roi_start:, :], config)

    assert mask.dtype == np.uint8
    unique = np.unique(mask)
    assert set(unique.tolist()).issubset({0, 255})
    assert mask.shape == (FRAME_H - roi_start, FRAME_W)
    assert np.count_nonzero(mask) > 50


def test_build_lane_mask_empty_input_returns_empty_array() -> None:
    config = _base_config()
    empty = np.zeros((0, 0, 3), dtype=np.uint8)
    mask = build_lane_mask(empty, config)
    assert mask.shape == (0, 0)


def test_build_lane_mask_drops_blob_shapes() -> None:
    roi = np.zeros((200, 400, 3), dtype=np.uint8)
    for t in range(160):
        y = 20 + t
        roi[y, 60 + t:60 + t + 6] = 255
        roi[y, 334 - t:334 - t + 6] = 255
    roi[80:130, 180:230] = 255
    config = LaneDetectionConfig(
        roi_start_ratio=0.0,
        min_component_aspect_ratio=2.5,
        min_component_area_px=30,
    )
    mask = build_lane_mask(roi, config)
    center_col_nz = int(np.count_nonzero(mask[:, 180:230]))
    assert center_col_nz == 0, f'blob leaked through: {center_col_nz}'
    assert np.count_nonzero(mask[:, :120]) > 0
    assert np.count_nonzero(mask[:, 280:]) > 0


def test_shape_filter_disabled_preserves_blobs() -> None:
    roi = np.zeros((200, 400, 3), dtype=np.uint8)
    roi[80:130, 180:230] = 255
    config = LaneDetectionConfig(
        roi_start_ratio=0.0,
        min_component_aspect_ratio=1.0,
        min_component_area_px=30,
    )
    mask = build_lane_mask(roi, config)
    assert np.count_nonzero(mask[:, 180:230]) > 0


def test_build_lane_mask_adaptive_handles_vertical_gradient() -> None:
    """A ROI with a strong top-dark / middle-bright / bottom-dark gradient
    must still produce lane pixels at the bottom (near-field), not only
    in the bright middle band."""
    roi = np.zeros((240, 480, 3), dtype=np.uint8)
    gradient = np.zeros((240, 480), dtype=np.uint8)
    for y in range(240):
        dist = abs(y - 80)
        base = max(40, 110 - dist // 2)
        gradient[y, :] = base
    for y in range(40, 220):
        lx = int(200 - (220 - y) * 0.6)
        rx = int(280 + (220 - y) * 0.6)
        gradient[y, lx:lx + 6] = min(255, int(gradient[y, 0]) + 30)
        gradient[y, rx:rx + 6] = min(255, int(gradient[y, 0]) + 30)
    roi[:, :, 0] = gradient
    roi[:, :, 1] = gradient
    roi[:, :, 2] = gradient
    config = LaneDetectionConfig(
        roi_start_ratio=0.0,
        white_adaptive_block_size=51,
        white_adaptive_c=-10,
        white_dark_floor=30,
        min_component_aspect_ratio=2.5,
        min_component_area_px=30,
    )
    mask = build_lane_mask(roi, config)
    bottom = mask[180:, :]
    assert np.count_nonzero(bottom) > 0, (
        'adaptive threshold failed to recover bottom lane pixels on a gradient'
    )
    assert np.count_nonzero(bottom[:, :240]) > 0
    assert np.count_nonzero(bottom[:, 240:]) > 0


def test_white_mask_falls_back_to_percentile_when_block_size_zero() -> None:
    """Setting white_adaptive_block_size=0 must use the legacy percentile path."""
    roi = np.full((120, 200, 3), 180, dtype=np.uint8)
    roi[40:60, 40:60] = 240
    config = LaneDetectionConfig(
        roi_start_ratio=0.0,
        white_adaptive_block_size=0,
        white_percentile=90.0,
        grayscale_threshold=200,
        lightness_threshold=100,
        saturation_threshold=200,
        min_component_aspect_ratio=1.0,
    )
    mask = build_lane_mask(roi, config)
    assert np.count_nonzero(mask[40:60, 40:60]) > 0


# ---------------------------------------------------------------------------
# detect_lane — double boundary
# ---------------------------------------------------------------------------


def test_detect_lane_centered_lane_yields_zero_offset() -> None:
    frame = _make_centered_lane_frame()
    config = _base_config()
    result = detect_lane(frame, config)

    assert result.lane_state == LANE_STATE_DOUBLE
    assert result.offset is not None
    assert abs(result.offset) < 0.05
    assert result.left_marker_x is not None
    assert result.right_marker_x is not None
    assert result.left_marker_x < FRAME_W // 2 < result.right_marker_x
    assert result.measured_lane_width_px is not None
    assert 180 <= result.measured_lane_width_px <= 220
    assert result.pair_row_count >= config.min_pair_row_count
    assert detected_marker_count(result) == 2


def test_detect_lane_offset_sign_when_lane_shifted_right() -> None:
    frame = _make_straight_lane_frame(lane_left_x=130, lane_right_x=300)
    config = _base_config()
    result = detect_lane(frame, config)

    assert result.lane_state == LANE_STATE_DOUBLE
    assert result.offset is not None
    assert result.offset > 0.10


def test_detect_lane_offset_sign_when_lane_shifted_left() -> None:
    frame = _make_straight_lane_frame(lane_left_x=20, lane_right_x=190)
    config = _base_config()
    result = detect_lane(frame, config)

    assert result.lane_state == LANE_STATE_DOUBLE
    assert result.offset is not None
    assert result.offset < -0.10


# ---------------------------------------------------------------------------
# detect_lane — single boundary
# ---------------------------------------------------------------------------


def test_detect_lane_left_only_uses_estimated_width() -> None:
    frame = np.full((FRAME_H, FRAME_W, 3), 40, dtype=np.uint8)
    _draw_line(frame, 60, 60, FRAME_H - 1, int(FRAME_H * 0.42))
    config = _base_config(allow_single_marker_inference=True)
    result = detect_lane(frame, config, estimated_lane_width_px=200.0)

    assert result.lane_state == LANE_STATE_LEFT_ONLY
    assert result.left_marker_x is not None
    assert result.right_marker_x is None
    assert result.offset is not None
    assert abs(result.offset) < 0.10


def test_detect_lane_right_only_uses_estimated_width() -> None:
    frame = np.full((FRAME_H, FRAME_W, 3), 40, dtype=np.uint8)
    _draw_line(frame, 260, 260, FRAME_H - 1, int(FRAME_H * 0.42))
    config = _base_config(allow_single_marker_inference=True)
    result = detect_lane(frame, config, estimated_lane_width_px=200.0)

    assert result.lane_state == LANE_STATE_RIGHT_ONLY
    assert result.left_marker_x is None
    assert result.right_marker_x is not None
    assert result.offset is not None
    assert abs(result.offset) < 0.10


def test_detect_lane_single_marker_inference_disabled_returns_lost() -> None:
    frame = np.full((FRAME_H, FRAME_W, 3), 40, dtype=np.uint8)
    _draw_line(frame, 60, 60, FRAME_H - 1, int(FRAME_H * 0.42))
    config = _base_config(allow_single_marker_inference=False)
    result = detect_lane(frame, config)

    assert result.lane_state == LANE_STATE_LOST
    assert result.offset is None


# ---------------------------------------------------------------------------
# detect_lane — edge cases
# ---------------------------------------------------------------------------


def test_detect_lane_no_markings_returns_lost() -> None:
    frame = np.full((FRAME_H, FRAME_W, 3), 40, dtype=np.uint8)
    config = _base_config()
    result = detect_lane(frame, config)

    assert result.lane_state == LANE_STATE_LOST
    assert result.offset is None
    assert result.left_marker_x is None
    assert result.right_marker_x is None
    assert result.measured_lane_width_px is None
    assert detected_marker_count(result) == 0


def test_detect_lane_rejects_too_narrow_lane() -> None:
    frame = np.full((FRAME_H, FRAME_W, 3), 40, dtype=np.uint8)
    _draw_line(frame, 150, 150, FRAME_H - 1, int(FRAME_H * 0.42))
    _draw_line(frame, 170, 170, FRAME_H - 1, int(FRAME_H * 0.42))
    config = _base_config(
        min_lane_width_ratio=0.25,
        allow_single_marker_inference=False,
    )
    result = detect_lane(frame, config)

    assert result.lane_state == LANE_STATE_LOST


def test_detect_lane_empty_frame_returns_lost() -> None:
    config = _base_config()
    result = detect_lane(np.zeros((0, 0, 3), dtype=np.uint8), config)
    assert result.lane_state == LANE_STATE_LOST


def test_detect_lane_heading_error_sign_for_right_curve() -> None:
    # Lane centerline drifts right as y decreases → heading_error > 0.
    frame = np.full((FRAME_H, FRAME_W, 3), 40, dtype=np.uint8)
    y_bottom = FRAME_H - 1
    y_top = int(FRAME_H * 0.42)
    _draw_line(frame, 60, 100, y_bottom, y_top)
    _draw_line(frame, 260, 300, y_bottom, y_top)
    config = _base_config()
    result = detect_lane(frame, config)

    assert result.lane_state == LANE_STATE_DOUBLE
    assert result.heading_error is not None
    assert result.heading_error > 0.0


def test_detect_lane_heading_error_sign_for_left_curve() -> None:
    frame = np.full((FRAME_H, FRAME_W, 3), 40, dtype=np.uint8)
    y_bottom = FRAME_H - 1
    y_top = int(FRAME_H * 0.42)
    _draw_line(frame, 100, 60, y_bottom, y_top)
    _draw_line(frame, 300, 260, y_bottom, y_top)
    config = _base_config()
    result = detect_lane(frame, config)

    assert result.lane_state == LANE_STATE_DOUBLE
    assert result.heading_error is not None
    assert result.heading_error < 0.0


# ---------------------------------------------------------------------------
# smoothing helpers
# ---------------------------------------------------------------------------


def test_smooth_value_first_sample_initializes() -> None:
    assert smooth_value(None, 0.5, 0.3) == 0.5


def test_smooth_value_holds_when_new_is_none() -> None:
    assert smooth_value(0.5, None, 0.3) == 0.5
    assert smooth_value(None, None, 0.3) is None


def test_smooth_value_ema_moves_toward_new() -> None:
    assert smooth_value(0.0, 1.0, 0.25) == pytest.approx(0.25)


def test_smooth_value_clamps_alpha() -> None:
    assert smooth_value(0.0, 1.0, 2.0) == pytest.approx(1.0)
    assert smooth_value(0.0, 1.0, -1.0) == pytest.approx(0.0)


# ---------------------------------------------------------------------------
# tracking stability
# ---------------------------------------------------------------------------


def test_tracking_stability_becomes_valid_after_streak() -> None:
    state = update_tracking_stability(
        detected=True,
        previous_valid_streak=0,
        previous_invalid_streak=0,
        has_previous_output=False,
        min_tracking_valid_streak=2,
        max_tracking_hold_frames=3,
    )
    assert state.tracking_valid is False
    assert state.next_valid_streak == 1

    state = update_tracking_stability(
        detected=True,
        previous_valid_streak=1,
        previous_invalid_streak=0,
        has_previous_output=False,
        min_tracking_valid_streak=2,
        max_tracking_hold_frames=3,
    )
    assert state.tracking_valid is True
    assert state.hold_previous_output is False
    assert state.next_valid_streak == 2


def test_tracking_stability_holds_dropouts_up_to_max_hold() -> None:
    state = update_tracking_stability(
        detected=False,
        previous_valid_streak=5,
        previous_invalid_streak=0,
        has_previous_output=True,
        min_tracking_valid_streak=2,
        max_tracking_hold_frames=3,
    )
    assert state.hold_previous_output is True
    assert state.tracking_valid is True
    assert state.next_invalid_streak == 1

    state = update_tracking_stability(
        detected=False,
        previous_valid_streak=5,
        previous_invalid_streak=3,
        has_previous_output=True,
        min_tracking_valid_streak=2,
        max_tracking_hold_frames=3,
    )
    assert state.hold_previous_output is False
    assert state.tracking_valid is False
    assert state.next_valid_streak == 0


def test_tracking_stability_without_previous_output_drops_immediately() -> None:
    state = update_tracking_stability(
        detected=False,
        previous_valid_streak=5,
        previous_invalid_streak=0,
        has_previous_output=False,
        min_tracking_valid_streak=2,
        max_tracking_hold_frames=3,
    )
    assert state.hold_previous_output is False
    assert state.tracking_valid is False
