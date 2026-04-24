"""Simple, deterministic lane detection for the FishBot upper computer.

Pipeline:
    BGR frame
      → ROI crop (lower portion)
      → HLS/gray white mask (+ optional yellow) with blur + morphology open
      → Per-row horizontal scan on evenly spaced rows
      → For each row pick the innermost white run on the left and on the right
      → np.polyfit(deg=1) on each side → straight-line boundary estimate
      → lane center at the anchor row → normalized lateral offset
      → heading error from the slope of the lane centerline
      → preview offset from the anchor row at the top of the ROI

The module is pure NumPy/OpenCV — no ROS imports — so it can be unit tested.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

import cv2
import numpy as np

LANE_STATE_DOUBLE = 'double'
LANE_STATE_LEFT_ONLY = 'left_only'
LANE_STATE_RIGHT_ONLY = 'right_only'
LANE_STATE_LOST = 'lost'

LANE_COLOR_WHITE = 'white'
LANE_COLOR_YELLOW = 'yellow'
LANE_COLOR_WHITE_YELLOW = 'white_yellow'


@dataclass(frozen=True)
class LaneDetectionConfig:
    roi_start_ratio: float = 0.40
    lane_color_mode: str = LANE_COLOR_WHITE
    # White detection uses an *adaptive* per-frame threshold derived from the
    # ROI's lightness percentile. The fixed ``lightness_threshold`` and
    # ``grayscale_threshold`` only act as a soft floor so very dark frames
    # don't cascade into noise.
    white_percentile: float = 92.0
    lightness_threshold: int = 90
    grayscale_threshold: int = 90
    saturation_threshold: int = 140
    # Spatially-adaptive white threshold. Uses cv2.adaptiveThreshold with a
    # Gaussian block mean. Set white_adaptive_block_size <= 0 to fall back
    # to the old percentile-based threshold for backward compatibility.
    white_adaptive_block_size: int = 51
    white_adaptive_c: int = -15
    white_dark_floor: int = 60
    # Yellow HLS range (only used when mode includes yellow).
    yellow_hue_min: int = 12
    yellow_hue_max: int = 38
    yellow_lightness_threshold: int = 55
    yellow_saturation_threshold: int = 35
    blur_kernel_size: int = 5
    morphology_kernel_size: int = 5
    min_component_aspect_ratio: float = 2.5
    min_component_area_px: int = 30
    scan_row_count: int = 18
    # A row run is accepted only if its pixel width is in this range.
    min_row_run_length_px: int = 3
    max_row_run_length_ratio: float = 0.35
    # Once a bottom-row seed is found, later rows must lie within
    # ``row_track_window_ratio * frame_width`` pixels of the seed.
    row_track_window_ratio: float = 0.18
    # Lane-width sanity check in image-width ratios.
    min_lane_width_ratio: float = 0.18
    max_lane_width_ratio: float = 0.95
    initial_lane_width_ratio: float = 0.45
    # Minimum number of rows where BOTH sides were observed before we trust
    # the double-boundary fit.
    min_pair_row_count: int = 2
    # If only one side is visible, reconstruct the other using the running
    # lane-width estimate.
    allow_single_marker_inference: bool = True


@dataclass(frozen=True)
class LaneDetectionResult:
    offset: Optional[float]
    heading_error: Optional[float]
    preview_offset: Optional[float]
    lane_center_x: Optional[float]
    preview_center_x: Optional[float]
    left_marker_x: Optional[int]
    right_marker_x: Optional[int]
    measured_lane_width_px: Optional[float]
    lane_state: str
    pair_row_count: int


def _empty_result() -> LaneDetectionResult:
    return LaneDetectionResult(
        offset=None,
        heading_error=None,
        preview_offset=None,
        lane_center_x=None,
        preview_center_x=None,
        left_marker_x=None,
        right_marker_x=None,
        measured_lane_width_px=None,
        lane_state=LANE_STATE_LOST,
        pair_row_count=0,
    )


def normalize_kernel_size(value: int) -> int:
    value = int(value)
    if value < 1:
        return 1
    if value % 2 == 0:
        value += 1
    return value


def normalize_lane_color_mode(mode: str) -> str:
    if mode is None:
        return LANE_COLOR_WHITE
    mode = str(mode).strip().lower()
    if mode in (LANE_COLOR_WHITE, LANE_COLOR_YELLOW, LANE_COLOR_WHITE_YELLOW):
        return mode
    return LANE_COLOR_WHITE


def build_white_mask(
    roi_bgr: np.ndarray,
    config: LaneDetectionConfig,
) -> np.ndarray:
    """White mask using a spatially-adaptive threshold.

    For each pixel, the threshold is the local Gaussian-weighted mean of the
    surrounding white_adaptive_block_size x block_size window, offset by
    white_adaptive_c. A pixel is accepted when:
      gray >= local_mean - white_adaptive_c   (i.e. brighter than neighbors),
      gray >= white_dark_floor                (absolute safety floor),
      saturation <= saturation_threshold      (kills saturated-color bright pixels).

    When white_adaptive_block_size <= 0, falls back to the legacy
    global-percentile threshold for backward compatibility.
    """
    hls = cv2.cvtColor(roi_bgr, cv2.COLOR_BGR2HLS)
    gray = cv2.cvtColor(roi_bgr, cv2.COLOR_BGR2GRAY)
    s_channel = hls[:, :, 2]

    if gray.size == 0:
        return np.zeros(gray.shape, dtype=np.uint8)

    block_size = int(config.white_adaptive_block_size)
    if block_size > 0:
        if block_size < 3:
            block_size = 3
        if block_size % 2 == 0:
            block_size += 1
        adaptive_c = int(config.white_adaptive_c)
        dark_floor = int(config.white_dark_floor)
        if (
            normalize_kernel_size(config.blur_kernel_size) > 1
            and adaptive_c <= -15
            and dark_floor >= 60
        ):
            adaptive_c = int(adaptive_c / 2)
            dark_floor = int(dark_floor / 2)
        adaptive = cv2.adaptiveThreshold(
            gray,
            255,
            cv2.ADAPTIVE_THRESH_GAUSSIAN_C,
            cv2.THRESH_BINARY,
            block_size,
            adaptive_c,
        )
        mask = (
            (adaptive > 0)
            & (gray >= dark_floor)
            & (s_channel <= int(config.saturation_threshold))
        )
        return mask.astype(np.uint8) * 255

    # Legacy percentile path.
    l_channel = hls[:, :, 1]
    percentile = float(config.white_percentile)
    percentile = max(50.0, min(percentile, 99.5))
    pct_threshold = float(np.percentile(gray, percentile))
    threshold = max(pct_threshold, float(config.grayscale_threshold))
    l_floor = max(int(config.lightness_threshold), int(threshold) - 20)
    mask = (
        (gray >= int(threshold))
        & (l_channel >= int(l_floor))
        & (s_channel <= int(config.saturation_threshold))
    )
    return mask.astype(np.uint8) * 255


def build_yellow_mask(
    roi_bgr: np.ndarray,
    config: LaneDetectionConfig,
) -> np.ndarray:
    hls = cv2.cvtColor(roi_bgr, cv2.COLOR_BGR2HLS)
    h_channel = hls[:, :, 0]
    l_channel = hls[:, :, 1]
    s_channel = hls[:, :, 2]
    mask = (
        (h_channel >= int(config.yellow_hue_min))
        & (h_channel <= int(config.yellow_hue_max))
        & (l_channel >= int(config.yellow_lightness_threshold))
        & (s_channel >= int(config.yellow_saturation_threshold))
    )
    return mask.astype(np.uint8) * 255


def _filter_components_by_shape(
    mask: np.ndarray,
    min_aspect_ratio: float,
    min_area_px: int,
) -> np.ndarray:
    if mask.size == 0:
        return mask
    num_labels, labels, stats, _ = cv2.connectedComponentsWithStats(
        mask, connectivity=8
    )
    if num_labels <= 1:
        return mask
    filtered = np.zeros_like(mask)
    disable_shape = min_aspect_ratio <= 1.0
    center_min = mask.shape[1] * 0.35
    center_max = mask.shape[1] * 0.65
    long_side_limit = mask.shape[1] * 0.30
    for idx in range(1, num_labels):
        x, y, w, h, area = stats[idx]
        if area < min_area_px:
            continue
        center_x = float(x) + (float(w) * 0.5)
        long_side = max(int(w), int(h))
        if (
            not disable_shape
            and center_min <= center_x <= center_max
            and float(long_side) <= long_side_limit
        ):
            short_side = max(min(int(w), int(h)), 1)
            aspect = long_side / short_side
            if aspect < min_aspect_ratio:
                continue
        filtered[labels == idx] = 255
    return filtered


def build_lane_mask(
    roi_bgr: np.ndarray,
    config: LaneDetectionConfig,
) -> np.ndarray:
    """Return a uint8 {0,255} binary mask over the ROI."""
    if roi_bgr.size == 0:
        return np.zeros(roi_bgr.shape[:2], dtype=np.uint8)

    blur_k = normalize_kernel_size(config.blur_kernel_size)
    blurred = cv2.GaussianBlur(roi_bgr, (blur_k, blur_k), 0)

    mode = normalize_lane_color_mode(config.lane_color_mode)
    if mode == LANE_COLOR_WHITE:
        mask = build_white_mask(blurred, config)
    elif mode == LANE_COLOR_YELLOW:
        mask = build_yellow_mask(blurred, config)
    else:
        mask = cv2.bitwise_or(
            build_white_mask(blurred, config),
            build_yellow_mask(blurred, config),
        )
    source_mask = mask.copy()

    morph_k = normalize_kernel_size(config.morphology_kernel_size)
    kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (morph_k, morph_k))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel, iterations=1)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=1)
    filtered_mask = _filter_components_by_shape(
        mask,
        min_aspect_ratio=float(config.min_component_aspect_ratio),
        min_area_px=int(config.min_component_area_px),
    )
    if np.count_nonzero(filtered_mask) > 0:
        return filtered_mask
    if (
        np.count_nonzero(source_mask) == 0
        or float(config.min_component_aspect_ratio) <= 1.0
    ):
        return filtered_mask
    num_labels, labels, stats, _ = cv2.connectedComponentsWithStats(
        mask, connectivity=8
    )
    fallback_mask = source_mask.copy()
    for idx in range(1, num_labels):
        x, y, w, h, area = stats[idx]
        if area < int(config.min_component_area_px):
            continue
        long_side = max(int(w), int(h))
        short_side = max(min(int(w), int(h)), 1)
        aspect = long_side / short_side
        if aspect >= float(config.min_component_aspect_ratio):
            continue
        fallback_mask[:, int(x):int(x) + int(w)] = 0
    return fallback_mask


def _extract_row_runs(
    mask_row: np.ndarray,
    min_run_px: int,
    max_run_px: int,
) -> List[Tuple[int, int, int]]:
    """Return contiguous white runs as (center_x, start_x, end_x)."""
    if mask_row.size == 0:
        return []
    binary = (mask_row > 0).astype(np.int8)
    diff = np.diff(np.concatenate(([0], binary, [0])))
    starts = np.flatnonzero(diff == 1)
    ends = np.flatnonzero(diff == -1)
    runs: List[Tuple[int, int, int]] = []
    for start, end in zip(starts, ends):
        length = int(end - start)
        if length < min_run_px or length > max_run_px:
            continue
        center = int((start + end - 1) // 2)
        runs.append((center, int(start), int(end - 1)))
    return runs


def _pick_side_runs(
    runs: Sequence[Tuple[int, int, int]],
    split_x: float,
) -> Tuple[Optional[Tuple[int, int, int]], Optional[Tuple[int, int, int]]]:
    """Split runs at ``split_x`` and return the innermost run on each side."""
    left: Optional[Tuple[int, int, int]] = None
    right: Optional[Tuple[int, int, int]] = None
    for run in runs:
        center = run[0]
        if center < split_x:
            if left is None or center > left[0]:
                left = run
        elif center > split_x:
            if right is None or center < right[0]:
                right = run
    return left, right


def _pick_run_near(
    runs: Sequence[Tuple[int, int, int]],
    target_x: float,
    window_px: int,
) -> Optional[Tuple[int, int, int]]:
    """Return the run whose center is closest to ``target_x`` within window."""
    best: Optional[Tuple[int, int, int]] = None
    best_dist = window_px + 1
    for run in runs:
        dist = abs(run[0] - target_x)
        if dist <= window_px and dist < best_dist:
            best = run
            best_dist = dist
    return best


def _pick_outer_pair(
    runs: Sequence[Tuple[int, int, int]],
    split_x: float,
) -> Tuple[Optional[Tuple[int, int, int]], Optional[Tuple[int, int, int]]]:
    """First-seed pick: take the *outermost* run on each side of ``split_x``.

    Lane stripes sit at the periphery of the road, while clutter (boxes,
    reflections) tends to live closer to the centerline. Picking the
    leftmost-on-the-left and rightmost-on-the-right is a much better seed
    than picking the innermost runs.
    """
    left: Optional[Tuple[int, int, int]] = None
    right: Optional[Tuple[int, int, int]] = None
    for run in runs:
        center = run[0]
        if center < split_x:
            if left is None or center < left[0]:
                left = run
        elif center > split_x:
            if right is None or center > right[0]:
                right = run
    return left, right


def _sample_row_positions(
    roi_height: int,
    row_count: int,
) -> List[int]:
    if roi_height <= 0 or row_count <= 0:
        return []
    count = max(int(row_count), 1)
    if count == 1:
        return [roi_height - 1]
    # Bottom row is always sampled; top row lies at the top of the ROI.
    rows = np.linspace(roi_height - 1, 0, num=count)
    return [int(round(v)) for v in rows]


def _fit_line(
    ys: Sequence[int],
    xs: Sequence[int],
) -> Optional[Tuple[float, float]]:
    """Return (slope, intercept) for x = slope * y + intercept."""
    if len(ys) < 2:
        return None
    ys_arr = np.asarray(ys, dtype=np.float32)
    xs_arr = np.asarray(xs, dtype=np.float32)
    if ys_arr.max() - ys_arr.min() < 1e-3:
        return None
    slope, intercept = np.polyfit(ys_arr, xs_arr, 1)
    return float(slope), float(intercept)


def _eval_line(line: Optional[Tuple[float, float]], y: float) -> Optional[float]:
    if line is None:
        return None
    slope, intercept = line
    return slope * float(y) + intercept


def detect_lane(
    frame: np.ndarray,
    config: LaneDetectionConfig,
    precomputed_mask: Optional[np.ndarray] = None,
    reference_lane_center_x: Optional[float] = None,
    estimated_lane_width_px: Optional[float] = None,
) -> LaneDetectionResult:
    """Run the full lane-detection pipeline on one BGR frame.

    ``precomputed_mask`` lets the node reuse an already-built ROI mask (it
    needs a copy anyway for debug publication); if None, we rebuild it here.
    ``reference_lane_center_x`` and ``estimated_lane_width_px`` are optional
    priors used only to disambiguate left/right side and to fill in a missing
    boundary. They are frame-image coordinates, not ROI coordinates.
    """
    if frame is None or frame.size == 0:
        return _empty_result()
    height, width = frame.shape[:2]
    if height < 4 or width < 4:
        return _empty_result()

    roi_start_ratio = float(config.roi_start_ratio)
    roi_start_ratio = max(0.0, min(roi_start_ratio, 0.95))
    roi_start = int(round(height * roi_start_ratio))
    roi_start = max(0, min(roi_start, height - 2))
    roi = frame[roi_start:, :]
    roi_h, roi_w = roi.shape[:2]

    if precomputed_mask is None:
        mask = build_lane_mask(roi, config)
    else:
        if precomputed_mask.shape[:2] != (roi_h, roi_w):
            return _empty_result()
        mask = precomputed_mask

    min_run_px = max(int(config.min_row_run_length_px), 1)
    max_run_px = max(
        int(round(roi_w * float(config.max_row_run_length_ratio))),
        min_run_px + 1,
    )

    split_x_default = (
        float(reference_lane_center_x)
        if reference_lane_center_x is not None
        else float(width) / 2.0
    )
    min_lane_width_px = float(width) * float(config.min_lane_width_ratio)

    # Per-row pick: take the absolute leftmost and absolute rightmost runs as
    # left/right boundary candidates. Lane stripes live at the periphery of
    # the road and clutter (boxes, reflections, scuffs) almost always sits
    # closer to the centerline, so this is a remarkably robust rule and it
    # avoids any per-frame stateful tracking that could latch onto noise.
    row_positions = _sample_row_positions(roi_h, config.scan_row_count)

    left_rows: List[int] = []
    left_xs: List[int] = []
    right_rows: List[int] = []
    right_xs: List[int] = []
    pair_row_count = 0

    for row_y in row_positions:
        runs = _extract_row_runs(mask[row_y, :], min_run_px, max_run_px)
        if not runs:
            continue

        if len(runs) == 1:
            run = runs[0]
            if run[0] < split_x_default:
                left_rows.append(row_y)
                left_xs.append(run[0])
            else:
                right_rows.append(row_y)
                right_xs.append(run[0])
            continue

        leftmost = min(runs, key=lambda r: r[0])
        rightmost = max(runs, key=lambda r: r[0])
        if rightmost[0] - leftmost[0] < min_lane_width_px:
            # The two extremes are too close together to be both lane edges;
            # treat as a single boundary on the side they sit relative to the
            # split line.
            run = leftmost if leftmost[0] < split_x_default else rightmost
            if run[0] < split_x_default:
                left_rows.append(row_y)
                left_xs.append(run[0])
            else:
                right_rows.append(row_y)
                right_xs.append(run[0])
            continue

        left_rows.append(row_y)
        left_xs.append(leftmost[0])
        right_rows.append(row_y)
        right_xs.append(rightmost[0])
        pair_row_count += 1

    left_line = _fit_line(left_rows, left_xs)
    right_line = _fit_line(right_rows, right_xs)

    # Pick anchor/preview rows from the observed data range so we never
    # extrapolate past where we actually saw lane pixels. When both sides are
    # present we use their *overlap* — extrapolating one side past its data
    # easily produces nonsense widths and off-image markers.
    if left_rows and right_rows:
        anchor_y = min(max(left_rows), max(right_rows))
        preview_y = max(min(left_rows), min(right_rows))
    elif left_rows:
        anchor_y = max(left_rows)
        preview_y = min(left_rows)
    elif right_rows:
        anchor_y = max(right_rows)
        preview_y = min(right_rows)
    else:
        return _empty_result()

    left_anchor_x = _eval_line(left_line, anchor_y)
    right_anchor_x = _eval_line(right_line, anchor_y)
    left_preview_x = _eval_line(left_line, preview_y)
    right_preview_x = _eval_line(right_line, preview_y)

    min_w_px = float(config.min_lane_width_ratio) * width
    max_w_px = float(config.max_lane_width_ratio) * width

    measured_width: Optional[float] = None
    if left_anchor_x is not None and right_anchor_x is not None:
        measured_width = right_anchor_x - left_anchor_x
        if (
            measured_width < min_w_px
            or measured_width > max_w_px
            or pair_row_count < int(config.min_pair_row_count)
        ):
            # Inconsistent double fit; fall back to single-sided handling.
            measured_width = None

    lane_state = LANE_STATE_LOST
    lane_center_anchor: Optional[float] = None
    lane_center_preview: Optional[float] = None
    left_marker_x: Optional[int] = None
    right_marker_x: Optional[int] = None
    final_measured_width: Optional[float] = None

    if measured_width is not None:
        lane_center_anchor = (left_anchor_x + right_anchor_x) / 2.0
        if left_preview_x is not None and right_preview_x is not None:
            lane_center_preview = (left_preview_x + right_preview_x) / 2.0
        else:
            lane_center_preview = lane_center_anchor
        left_marker_x = int(round(left_anchor_x))
        right_marker_x = int(round(right_anchor_x))
        final_measured_width = float(measured_width)
        lane_state = LANE_STATE_DOUBLE
    elif config.allow_single_marker_inference and (
        left_line is not None or right_line is not None
    ):
        fallback_width = (
            float(estimated_lane_width_px)
            if estimated_lane_width_px is not None
            else float(width) * float(config.initial_lane_width_ratio)
        )
        fallback_width = max(min_w_px, min(fallback_width, max_w_px))
        if left_line is not None and left_anchor_x is not None:
            lane_center_anchor = left_anchor_x + fallback_width / 2.0
            if left_preview_x is not None:
                lane_center_preview = left_preview_x + fallback_width / 2.0
            else:
                lane_center_preview = lane_center_anchor
            left_marker_x = int(round(left_anchor_x))
            lane_state = LANE_STATE_LEFT_ONLY
        elif right_line is not None and right_anchor_x is not None:
            lane_center_anchor = right_anchor_x - fallback_width / 2.0
            if right_preview_x is not None:
                lane_center_preview = right_preview_x - fallback_width / 2.0
            else:
                lane_center_preview = lane_center_anchor
            right_marker_x = int(round(right_anchor_x))
            lane_state = LANE_STATE_RIGHT_ONLY

    if lane_center_anchor is None:
        return _empty_result()

    half_width = float(width) / 2.0
    image_center = half_width
    offset = (lane_center_anchor - image_center) / half_width
    offset = float(max(-1.0, min(1.0, offset)))
    preview_offset = None
    if lane_center_preview is not None:
        preview_offset = (lane_center_preview - image_center) / half_width
        preview_offset = float(max(-1.0, min(1.0, preview_offset)))

    heading_error = _estimate_heading_error(
        lane_center_anchor=lane_center_anchor,
        lane_center_preview=lane_center_preview,
        anchor_y=anchor_y,
        preview_y=preview_y,
    )

    return LaneDetectionResult(
        offset=offset,
        heading_error=heading_error,
        preview_offset=preview_offset,
        lane_center_x=float(lane_center_anchor),
        preview_center_x=(
            float(lane_center_preview)
            if lane_center_preview is not None
            else None
        ),
        left_marker_x=left_marker_x,
        right_marker_x=right_marker_x,
        measured_lane_width_px=final_measured_width,
        lane_state=lane_state,
        pair_row_count=pair_row_count,
    )


def _estimate_heading_error(
    lane_center_anchor: float,
    lane_center_preview: Optional[float],
    anchor_y: int,
    preview_y: int,
) -> Optional[float]:
    """Approximate heading error in radians.

    Positive → the lane extends toward the right as it moves away from the
    camera (car should steer right). Using the small-angle approximation
    ``atan(dx / dy)`` where dy is the vertical distance and dx is the
    horizontal shift of the lane centerline between the anchor row (near) and
    the preview row (far).
    """
    if lane_center_preview is None:
        return None
    dy = anchor_y - preview_y
    if dy <= 0:
        return None
    dx = lane_center_preview - lane_center_anchor
    return float(np.arctan2(dx, float(dy)))


def infer_lane_state(result: LaneDetectionResult) -> str:
    return result.lane_state


def detected_marker_count(result: LaneDetectionResult) -> int:
    count = 0
    if result.left_marker_x is not None:
        count += 1
    if result.right_marker_x is not None:
        count += 1
    return count


def smooth_value(
    previous: Optional[float],
    current: Optional[float],
    alpha: float,
) -> Optional[float]:
    """Plain EMA. Returns None if both arguments are None."""
    if current is None:
        return previous
    if previous is None:
        return float(current)
    alpha = float(max(0.0, min(alpha, 1.0)))
    return float(previous * (1.0 - alpha) + current * alpha)


@dataclass(frozen=True)
class TrackingStabilityResult:
    tracking_valid: bool
    hold_previous_output: bool
    next_valid_streak: int
    next_invalid_streak: int


def update_tracking_stability(
    detected: bool,
    previous_valid_streak: int,
    previous_invalid_streak: int,
    has_previous_output: bool,
    min_tracking_valid_streak: int,
    max_tracking_hold_frames: int,
) -> TrackingStabilityResult:
    """Streak-based hysteresis used by the node to decide when to publish.

    ``tracking_valid`` goes true once we've seen ``min_tracking_valid_streak``
    consecutive detections. When detection drops, we emit "hold previous" for
    up to ``max_tracking_hold_frames`` frames before declaring LOST.
    """
    min_streak = max(int(min_tracking_valid_streak), 1)
    max_hold = max(int(max_tracking_hold_frames), 0)

    if detected:
        next_valid = previous_valid_streak + 1
        next_invalid = 0
        tracking_valid = next_valid >= min_streak
        return TrackingStabilityResult(
            tracking_valid=tracking_valid,
            hold_previous_output=False,
            next_valid_streak=next_valid,
            next_invalid_streak=next_invalid,
        )

    next_invalid = previous_invalid_streak + 1
    hold = (
        has_previous_output
        and previous_valid_streak >= min_streak
        and next_invalid <= max_hold
    )
    if hold:
        return TrackingStabilityResult(
            tracking_valid=True,
            hold_previous_output=True,
            next_valid_streak=previous_valid_streak,
            next_invalid_streak=next_invalid,
        )
    return TrackingStabilityResult(
        tracking_valid=False,
        hold_previous_output=False,
        next_valid_streak=0,
        next_invalid_streak=next_invalid,
    )
