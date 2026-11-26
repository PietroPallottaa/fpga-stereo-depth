#!/usr/bin/env python3
"""
ncc_golden.py - golden models for the FPGA ZNCC (zero-mean normalized
cross-correlation) stereo core.

Two models of the SAME algorithm are provided:

  ncc_disparity_float(left, right, params)
      Reference model. Exact integer window sums, float64 arithmetic.

  ncc_disparity_fixed(left, right, params, fixed_config)
      Bit-accurate model of what the hardware will compute: integer
      arithmetic only, and NO division or square root inside the
      per-disparity datapath.

Both return (disparity_map, score_map, status_map). Rejected pixels are NaN in
the disparity map and carry a STATUS_* code in the status map.

----------------------------------------------------------------------------
PIPELINE (identical in both models)
----------------------------------------------------------------------------
  1. Window statistics of both images (sums, sums of squares) -> per-pixel
     mean/variance information. Independent of the disparity.
  2. For every candidate disparity d: cross-correlation window sum between the
     left image and the right image shifted by d, turned into a ZNCC score.
  3. Pick the disparity with the best score (winner-take-all).
  4. Reject unreliable pixels: no texture, no valid candidate, score too low,
     best match not unique enough ("margin"), left-right inconsistency.
  5. Refine the integer disparity to sub-pixel with a parabola fit.

----------------------------------------------------------------------------
POLICIES FIXED FOR THE HARDWARE
----------------------------------------------------------------------------
  1. Border: every window must lie fully inside the image (no replicated
     padding). A candidate (y, x, d) is valid only if
         half_window <= y < height - half_window
         d + half_window <= x < width - half_window
     Pixels outside the interior get STATUS_BORDER.
  2. Sub-pixel refinement is skipped (offset 0) if either neighbouring
     candidate is invalid.
  3. A right pixel with no valid candidate FAILS the left-right check.
  4. The texture test is exact integer arithmetic in both models.

----------------------------------------------------------------------------
NOTATION (math symbol -> variable name used in the code)
----------------------------------------------------------------------------
  N    = window_area                        pixels per window (15*15 = 225)
  SL   = left_window_sum                    sum of left pixels in the window
  SR   = right_window_sum                   sum of right pixels in the window
  SLR  = cross_window_sum                   sum of left*right products
  VL   = left_scaled_variance  = N*SLL - SL^2   (= N^2 * variance of left)
  VR   = right_scaled_variance = N*SRR - SR^2   (= N^2 * variance of right)
  C    = scaled_covariance     = N*SLR - SL*SR  (= N^2 * covariance, signed)

  ZNCC = C / sqrt(VL * VR)         (in [-1, 1]; the N^2 factors cancel)

----------------------------------------------------------------------------
HOW THE FIXED-POINT MODEL AVOIDS DIVIDE AND SQUARE ROOT
----------------------------------------------------------------------------
For ONE left pixel, the factor 1/sqrt(VL) is the same for every candidate
disparity, so it cannot change which candidate wins. Candidates are therefore
ranked with only the right-side factor:

    lane_score = ((C >> cov_shift) * right_inv_sqrt_code) >> score_shift
    right_inv_sqrt_code = round(2^inv_sqrt_frac_bits / sqrt(VR(x - d)))

The left factor is applied ONCE per pixel (not once per disparity) when the
score threshold and the margin threshold are checked:

    ZNCC ~= lane_score * left_inv_sqrt_code
            / 2^(2*inv_sqrt_frac_bits - cov_shift - score_shift)

The sub-pixel offset uses lane scores directly, because the left factor
cancels in its ratio. For the right-referenced search (left-right check) the
common factor is 1/sqrt(VR(xr)) instead, so candidates are ranked with
left_inv_sqrt_code evaluated at the left pixel xr + d.
"""
import argparse
import glob
import math
import os
import csv
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore

#read bag
def norm(t):
    return t.lstrip("/")

def image_msg_to_numpy(msg):
    """sensor_msgs/Image -> ndarray (gestisce step e encoding comuni)."""
    enc = msg.encoding
    h, w = msg.height, msg.width
    data = np.asarray(msg.data, dtype=np.uint8)

    if enc in ("32FC1", "32FC"):
        itemsize, dtype, ch = 4, np.float32, 1
    elif enc in ("16UC1", "mono16"):
        itemsize, dtype, ch = 2, np.uint16, 1
    elif enc in ("mono8", "8UC1"):
        itemsize, dtype, ch = 1, np.uint8, 1
    elif enc in ("bgr8", "rgb8"):
        itemsize, dtype, ch = 1, np.uint8, 3
    elif enc in ("bgra8", "rgba8"):
        itemsize, dtype, ch = 1, np.uint8, 4
    else:
        raise ValueError(f"Encoding non supportato: {enc}")

    rows = data.reshape(h, msg.step)[:, : w * ch * itemsize]
    arr = np.ascontiguousarray(rows).view(dtype).reshape(h, w, ch)
    arr = arr[:, :, 0] if ch == 1 else arr
    return arr, enc


def to_gray_u8(arr, enc):
    """Decoded image -> single-channel uint8 (what the integer models expect)."""
    if arr.ndim == 2:
        g = arr
    elif enc == "bgra8":
        g = cv2.cvtColor(arr, cv2.COLOR_BGRA2GRAY)
    elif enc == "rgba8":
        g = cv2.cvtColor(arr, cv2.COLOR_RGBA2GRAY)
    elif enc == "rgb8":
        g = cv2.cvtColor(arr, cv2.COLOR_RGB2GRAY)
    else:  # bgr8
        g = cv2.cvtColor(arr, cv2.COLOR_BGR2GRAY)
    if g.dtype == np.uint16:
        g = (g >> 8).astype(np.uint8)
    elif g.dtype != np.uint8:
        raise ValueError(f"Encoding non utilizzabile per lo stereo: {enc}")
    return g


def stamp_ns(msg):
    return int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)


def read_bag(bag_path, scale=1.0, every=1, max_pairs=None):
    """
    Generator: yields (left_gray_u8, right_gray_u8) as soon as BOTH images of a
    stereo pair have been read from the bag. Nothing is buffered beyond the
    few unmatched messages waiting for their partner, so the caller can run
    the NCC on each pair while the bag is still being read.
    """
    want = {"zed/zed_node/left/image_rect_color": "left",
            "zed/zed_node/right/image_rect_color": "right"}
    pending = {}  # stamp_ns -> {"left": msg, "right": msg}
    seen = 0
    yielded = 0

    typestore = get_typestore(getattr(Stores, "ROS2_HUMBLE"))
    with AnyReader([Path(bag_path)], default_typestore=typestore) as reader:
        conns = [c for c in reader.connections if norm(c.topic) in want]
        found = {norm(c.topic) for c in conns}
        missing = set(want) - found
        if missing:
            avail = "\n  ".join(c.topic for c in reader.connections)
            raise SystemExit(f"Topic non trovati: {missing}\nDisponibili:\n  {avail}")

        for conn, ts, raw in reader.messages(connections=conns):
            kind = want[norm(conn.topic)]
            msg = reader.deserialize(raw, conn.msgtype)
            st = stamp_ns(msg)
            slot = pending.setdefault(st, {})
            slot[kind] = msg
            if len(slot) < len(want):
                # pulizia timestamp vecchi mai completati
                if len(pending) > 50:
                    for k in sorted(pending)[:-20]:
                        pending.pop(k)
                continue

            del pending[st]
            seen += 1
            if (seen - 1) % every:
                continue

            # ---- decodifica ----
            l_arr, l_enc = image_msg_to_numpy(slot["left"])
            r_arr, r_enc = image_msg_to_numpy(slot["right"])
            L = to_gray_u8(l_arr, l_enc)
            R = to_gray_u8(r_arr, r_enc)
            if scale != 1.0:
                L = cv2.resize(L, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
                R = cv2.resize(R, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)

            yield L, R  # the caller processes this pair right now

            yielded += 1
            if max_pairs is not None and yielded >= max_pairs:
                return


# ----------------------------------------------------------------------------
# Constants
# ----------------------------------------------------------------------------

# Status code stored for every pixel. STATUS_OK means "disparity is valid".
# The numeric order is also the priority order used when several tests reject
# the same pixel (later = higher priority).
(STATUS_OK,
 STATUS_TEXTURE,         # left window too flat (variance below threshold)
 STATUS_NO_CANDIDATE,    # no valid candidate disparity at all
 STATUS_LOW_SCORE,       # best ZNCC score below min_score
 STATUS_AMBIGUOUS,       # best score not far enough above the runner-up
 STATUS_LEFT_RIGHT,      # left-right consistency check failed
 STATUS_BORDER,          # window would leave the image
 ) = range(7)

# Marks "no valid candidate" in the fixed-point score volumes. It is the most
# negative int32, so it can never win an argmax against a real score.
INVALID_SCORE_FIXED = int(np.iinfo(np.int32).min)

# Same idea for the float model (a real ZNCC score is always >= -1).
INVALID_SCORE_FLOAT = -2.0

# Disparity value used for a right pixel that has no valid candidate. It is
# far from any real disparity, so the left-right check always fails for it.
NO_CANDIDATE_DISPARITY = -10 ** 6


# ----------------------------------------------------------------------------
# Configuration
# ----------------------------------------------------------------------------
@dataclass
class MatchingParams:
    """Algorithm parameters (shared by the float and fixed-point models)."""
    window_size: int = 15            # side of the square matching window (odd)
    min_disparity: int = 0           # first candidate disparity (pixels)
    max_disparity: int = 127         # last candidate disparity (128 candidates)
    min_score: float = 0.85          # minimum ZNCC of the winning candidate
    min_texture_variance: float = 5.0  # min window variance (gray levels^2)
    min_score_margin: float = 0.03   # winner must beat runner-up by this much
    lr_tolerance: int = 1            # max |left disp - right disp| (pixels)
    subpixel: bool = True            # enable parabola sub-pixel refinement


@dataclass
class FixedPointConfig:
    """Bit-level choices of the fixed-point model."""
    inv_sqrt_frac_bits: int = 25     # fractional bits of 1/sqrt(variance) code
                                     # (25 -> code fits 17 bits = DSP48E1 port)
    cov_shift: int = 8               # right shift of the covariance before the
                                     # lane multiplier (drops low-order bits)
    score_shift: int = 10            # right shift of the lane multiplier output
    subpixel_frac_bits: int = 3      # fractional bits of the sub-pixel offset
                                     # (3 -> steps of 1/8 pixel)


# ----------------------------------------------------------------------------
# Shared building blocks
# ----------------------------------------------------------------------------
def _window_sums(image, window_size):
    """
    Exact sum of every window_size x window_size neighbourhood, in int64.

    Uses an integral image (running 2D sum): the sum over any rectangle is
    four lookups. Entries whose window would leave the image are left as 0;
    callers mask them out through the interior mask.
    """
    height, width = image.shape
    half_window = window_size // 2

    # integral[y, x] = sum of image[:y, :x]. The extra first row and column
    # of zeros make the rectangle formula below work at the image edges.
    integral = np.zeros((height + 1, width + 1), np.int64)
    integral[1:, 1:] = image.cumsum(0, dtype=np.int64).cumsum(1)

    window_sums = np.zeros((height, width), np.int64)
    # For a window centred on (y, x), sum = I[y+h+1, x+h+1] - I[y-h, x+h+1]
    #                                       - I[y+h+1, x-h] + I[y-h, x-h].
    # Written with slices so it covers every valid centre at once.
    window_sums[half_window:height - half_window,
                half_window:width - half_window] = (
        integral[window_size:, window_size:]
        - integral[:height - window_size + 1, window_size:]
        - integral[window_size:, :width - window_size + 1]
        + integral[:height - window_size + 1, :width - window_size + 1])
    return window_sums


def _shift_columns_right(array, shift):
    """Return out[:, x] = array[:, x - shift]; the first `shift` columns are 0."""
    shifted = np.zeros_like(array)
    if shift < array.shape[1]:
        shifted[:, shift:] = array[:, :array.shape[1] - shift]
    return shifted


@dataclass
class ImageStatistics:
    """Disparity-independent quantities computed once per image pair."""
    left_pixels: np.ndarray            # left image as int64
    right_pixels: np.ndarray           # right image as int64
    window_area: int                   # N = window_size^2
    half_window: int                   # window_size // 2
    left_window_sum: np.ndarray        # SL
    right_window_sum: np.ndarray       # SR
    left_scaled_variance: np.ndarray   # VL = N^2 * variance(left window)
    right_scaled_variance: np.ndarray  # VR = N^2 * variance(right window)
    texture_threshold: int             # variance threshold in the VL/VR scale
    interior_mask: np.ndarray          # True where a full window fits
    height: int
    width: int


def _compute_image_statistics(left_image, right_image, params):
    """STEP 1: window sums and variances of both images."""
    assert params.window_size % 2 == 1, "window size must be odd"
    height, width = left_image.shape
    half_window = params.window_size // 2
    window_area = params.window_size * params.window_size

    # int64 so that sums of squares and the products below never overflow.
    left_pixels = left_image.astype(np.int64)
    right_pixels = right_image.astype(np.int64)

    # SL, SR: sum of pixel values in each window.
    left_window_sum = _window_sums(left_pixels, params.window_size)
    right_window_sum = _window_sums(right_pixels, params.window_size)

    # N*SLL - SL^2 equals N^2 * variance. Computing it with integers keeps it
    # exact (no cancellation error as in E[x^2] - E[x]^2 with floats).
    left_scaled_variance = (
        window_area * _window_sums(left_pixels * left_pixels, params.window_size)
        - left_window_sum * left_window_sum)
    right_scaled_variance = (
        window_area * _window_sums(right_pixels * right_pixels, params.window_size)
        - right_window_sum * right_window_sum)

    # variance >= min_texture_variance  <=>  VL >= min_texture_variance * N^2.
    # ceil() makes the integer comparison identical to the real-valued one.
    texture_threshold = int(math.ceil(
        params.min_texture_variance * window_area * window_area))

    # Pixels whose full window fits inside the image.
    interior_mask = np.zeros((height, width), bool)
    interior_mask[half_window:height - half_window,
                  half_window:width - half_window] = True

    return ImageStatistics(left_pixels, right_pixels, window_area, half_window,
                           left_window_sum, right_window_sum,
                           left_scaled_variance, right_scaled_variance,
                           texture_threshold, interior_mask, height, width)


def _iterate_disparities(stats, params):
    """
    STEP 2 (shared part): for every candidate disparity d, yield

        candidate_index              position in the score volume (0-based)
        disparity                    the candidate disparity d
        scaled_covariance            C(y, x) between left(y, x) and right(y, x-d)
        shifted_right_scaled_variance  VR(y, x-d)
        candidate_valid              True where this (y, x, d) may be used

    Convention: pixel (y, x) in the left image corresponds to (y, x - d) in
    the right image.
    """
    texture_threshold = stats.texture_threshold
    left_has_texture = stats.left_scaled_variance >= texture_threshold
    right_has_texture = stats.right_scaled_variance >= texture_threshold
    column_index = np.arange(stats.width)[None, :]

    for candidate_index, disparity in enumerate(
            range(params.min_disparity, params.max_disparity + 1)):
        if disparity >= stats.width:
            break

        # Per-pixel products left(y, x) * right(y, x - d). Columns x < d have
        # no right pixel; they stay 0 and are masked out below.
        pixel_products = np.zeros((stats.height, stats.width), np.int64)
        pixel_products[:, disparity:] = (
            stats.left_pixels[:, disparity:]
            * stats.right_pixels[:, :stats.width - disparity])

        # SLR: window sum of those products (the only per-disparity sum).
        cross_window_sum = _window_sums(pixel_products, params.window_size)

        # SR and VR evaluated at the right pixel (y, x - d).
        shifted_right_window_sum = _shift_columns_right(
            stats.right_window_sum, disparity)
        shifted_right_scaled_variance = _shift_columns_right(
            stats.right_scaled_variance, disparity)

        # A candidate is usable only if
        #  - the left window fits (interior_mask),
        #  - the RIGHT window fits: x - d - half_window >= 0,
        #  - both windows have enough texture.
        candidate_valid = (
            stats.interior_mask
            & (column_index >= disparity + stats.half_window)
            & left_has_texture
            & _shift_columns_right(right_has_texture, disparity))

        # C = N*SLR - SL*SR  (N^2 times the covariance).
        scaled_covariance = (stats.window_area * cross_window_sum
                             - stats.left_window_sum * shifted_right_window_sum)

        yield (candidate_index, disparity, scaled_covariance,
               shifted_right_scaled_variance, candidate_valid)


def _select_best_candidate(score_volume, invalid_score):
    """
    STEP 3: winner-take-all over the disparity axis (axis 0).

    Returns, per pixel:
        best_index          index of the best candidate (ties -> lowest index)
        best_score          its score
        score_prev          score of the candidate just before the best one
        score_next          score of the candidate just after the best one
        second_best_score   best score among candidates that are NOT the winner
                            or its two direct neighbours (used by the margin
                            test: a real runner-up elsewhere means ambiguity)
    """
    num_candidates = score_volume.shape[0]
    best_index = score_volume.argmax(0)
    best_score = np.take_along_axis(score_volume, best_index[None], 0)[0]

    # Neighbours for the sub-pixel parabola. Indices are clipped at the ends;
    # callers must ignore the result when best_index is 0 or the last index.
    prev_index = np.clip(best_index - 1, 0, num_candidates - 1)
    next_index = np.clip(best_index + 1, 0, num_candidates - 1)
    score_prev = np.take_along_axis(score_volume, prev_index[None], 0)[0]
    score_next = np.take_along_axis(score_volume, next_index[None], 0)[0]

    # Runner-up: maximum over candidates farther than 1 from the winner.
    # Looping over disparities avoids a temporary copy of the whole volume.
    second_best_score = np.full(best_score.shape, invalid_score,
                                score_volume.dtype)
    for candidate_index in range(num_candidates):
        is_far_from_winner = np.abs(candidate_index - best_index) > 1
        candidate_scores = np.where(is_far_from_winner,
                                    score_volume[candidate_index],
                                    invalid_score)
        np.maximum(second_best_score, candidate_scores, out=second_best_score)

    return best_index, best_score, score_prev, score_next, second_best_score


def _right_referenced_disparity(right_ref_score_volume, invalid_score,
                                min_disparity):
    """
    STEP 4a (left-right check): winner-take-all with the RIGHT image as the
    reference. Returns the best disparity per right pixel, or
    NO_CANDIDATE_DISPARITY where that right pixel has no valid candidate.
    """
    best_index = right_ref_score_volume.argmax(0)
    best_score = np.take_along_axis(right_ref_score_volume,
                                    best_index[None], 0)[0]
    right_ref_disparity = (best_index + min_disparity).astype(np.int64)
    right_ref_disparity[best_score == invalid_score] = NO_CANDIDATE_DISPARITY
    return right_ref_disparity


def _left_right_inconsistent(right_ref_disparity, left_integer_disparity,
                             tolerance):
    """
    STEP 4b: True where the left-referenced and right-referenced disparities
    disagree by more than `tolerance` pixels.

    A left pixel x with disparity d matches the right pixel x - d. That right
    pixel should, in turn, point back to a disparity close to d.
    """
    width = right_ref_disparity.shape[1]
    matching_right_x = np.clip(
        np.arange(width)[None, :] - left_integer_disparity, 0, width - 1)
    disparity_seen_from_right = np.take_along_axis(
        right_ref_disparity, matching_right_x, 1)
    return np.abs(disparity_seen_from_right - left_integer_disparity) > tolerance


def _build_status_map(shape, rejection_layers):
    """
    Combine rejection masks into one status map. `rejection_layers` is a list
    of (status_code, mask) ordered from LOWEST to HIGHEST priority; a later
    layer overwrites an earlier one where both masks are True.
    """
    status_map = np.full(shape, STATUS_OK, np.uint8)
    for status_code, mask in rejection_layers:
        status_map[mask] = status_code
    return status_map


# ----------------------------------------------------------------------------
# Float reference model
# ----------------------------------------------------------------------------
def ncc_disparity_float(left_image, right_image, params=MatchingParams()):
    """
    Reference ZNCC stereo. Window sums are exact integers; the only
    floating-point operations are the square root and the division that
    produce the ZNCC score.
    """
    stats = _compute_image_statistics(left_image, right_image, params)
    height, width = stats.height, stats.width
    num_candidates = params.max_disparity - params.min_disparity + 1

    # ---- STEP 2: ZNCC score volume with the LEFT image as reference ---------
    # left_ref_score_volume[i, y, x] = ZNCC between the window around left
    # pixel (y, x) and the window around right pixel (y, x - d_i).
    left_ref_score_volume = np.full((num_candidates, height, width),
                                    INVALID_SCORE_FLOAT, np.float32)
    left_scaled_variance_float = stats.left_scaled_variance.astype(np.float64)

    for (candidate_index, disparity, scaled_covariance,
         shifted_right_scaled_variance, candidate_valid) in \
            _iterate_disparities(stats, params):
        # ZNCC = C / sqrt(VL * VR). Computed only where the candidate is valid
        # (elsewhere VL or VR may be zero).
        scores = np.full((height, width), INVALID_SCORE_FLOAT)
        denominator = np.sqrt(left_scaled_variance_float
                              * shifted_right_scaled_variance.astype(np.float64))
        scores[candidate_valid] = (scaled_covariance[candidate_valid]
                                   / denominator[candidate_valid])
        left_ref_score_volume[candidate_index] = scores

    # Right-referenced volume for the left-right check. ZNCC is symmetric, so
    # it is just the left-referenced volume re-indexed: the score of left
    # pixel x with disparity d is the score of right pixel x - d.
    right_ref_score_volume = np.full_like(left_ref_score_volume,
                                          INVALID_SCORE_FLOAT)
    for candidate_index, disparity in enumerate(
            range(params.min_disparity, params.max_disparity + 1)):
        if disparity >= width:
            break
        right_ref_score_volume[candidate_index, :, :width - disparity] = \
            left_ref_score_volume[candidate_index, :, disparity:]

    # ---- STEP 3: winner-take-all -------------------------------------------
    (best_index, best_score, score_prev, score_next,
     second_best_score) = _select_best_candidate(
        left_ref_score_volume, np.float32(INVALID_SCORE_FLOAT))
    integer_disparity = best_index + params.min_disparity

    # ---- STEP 4: rejection tests -------------------------------------------
    no_texture = stats.left_scaled_variance < stats.texture_threshold
    outside_border = ~stats.interior_mask
    # Texture-less pixels are reported as such, not as "no candidate".
    no_candidate = (best_score == INVALID_SCORE_FLOAT) & ~no_texture
    low_score = ((best_score < params.min_score)
                 & ~no_texture & ~no_candidate)
    ambiguous = (best_score - second_best_score) < params.min_score_margin
    left_right_failed = _left_right_inconsistent(
        _right_referenced_disparity(right_ref_score_volume,
                                    np.float32(INVALID_SCORE_FLOAT),
                                    params.min_disparity),
        integer_disparity, params.lr_tolerance)

    # ---- STEP 5: sub-pixel refinement --------------------------------------
    # Fit a parabola through (score_prev, best_score, score_next) at positions
    # (-1, 0, +1). Its vertex is at  0.5*(prev - next) / (prev - 2*best + next).
    refined_disparity = integer_disparity.astype(np.float64)
    if params.subpixel:
        can_refine = ((best_index > 0) & (best_index < num_candidates - 1)
                      & (score_prev != INVALID_SCORE_FLOAT)
                      & (score_next != INVALID_SCORE_FLOAT)
                      & ~no_candidate)
        curvature = (score_prev - 2 * best_score + score_next).astype(np.float64)
        offset = np.zeros_like(refined_disparity)
        offset[can_refine] = (0.5 * (score_prev[can_refine] - score_next[can_refine])
                              / curvature[can_refine])
        refined_disparity += np.clip(offset, -0.5, 0.5)

    status_map = _build_status_map((height, width), [
        (STATUS_LEFT_RIGHT, left_right_failed),
        (STATUS_AMBIGUOUS, ambiguous),
        (STATUS_LOW_SCORE, low_score),
        (STATUS_NO_CANDIDATE, no_candidate),
        (STATUS_TEXTURE, no_texture),
        (STATUS_BORDER, outside_border)])

    disparity_map = refined_disparity.astype(np.float32)
    disparity_map[status_map != STATUS_OK] = np.nan
    return disparity_map, best_score.astype(np.float32), status_map


# ----------------------------------------------------------------------------
# Bit-accurate fixed-point model
# ----------------------------------------------------------------------------
def inverse_sqrt_code(scaled_variance, is_valid, frac_bits):
    """
    Integer code of 1 / sqrt(variance):  round(2^frac_bits / sqrt(V)).

    Ideal (exactly rounded) version. It is isolated in one function so the
    real hardware implementation (lookup table with leading-zero
    normalisation) can be modelled here later. 0 where is_valid is False.
    """
    exact = np.rint(2.0 ** frac_bits
                    / np.sqrt(np.maximum(scaled_variance, 1).astype(np.float64)))
    return np.where(is_valid, exact, 0).astype(np.int64)


def ncc_disparity_fixed(left_image, right_image, params=MatchingParams(),
                        fixed_config=FixedPointConfig(), observed_maxima=None):
    """
    Bit-accurate fixed-point ZNCC stereo.

    If `observed_maxima` is a dict, it is filled with the largest magnitude
    seen at the main datapath nodes (use it to choose bit widths).
    """
    stats = _compute_image_statistics(left_image, right_image, params)
    height, width = stats.height, stats.width
    num_candidates = params.max_disparity - params.min_disparity + 1
    cfg = fixed_config

    left_has_texture = stats.left_scaled_variance >= stats.texture_threshold
    right_has_texture = stats.right_scaled_variance >= stats.texture_threshold

    # One inverse-square-root code per pixel and per image (not per disparity).
    left_inv_sqrt_code = inverse_sqrt_code(stats.left_scaled_variance,
                                           left_has_texture,
                                           cfg.inv_sqrt_frac_bits)
    right_inv_sqrt_code = inverse_sqrt_code(stats.right_scaled_variance,
                                            right_has_texture,
                                            cfg.inv_sqrt_frac_bits)

    # ---- STEP 2: lane scores for every disparity ---------------------------
    # int32 volumes initialised to "invalid candidate".
    left_ref_score_volume = np.full((num_candidates, height, width),
                                    INVALID_SCORE_FIXED, np.int32)
    right_ref_score_volume = np.full((num_candidates, height, width),
                                     INVALID_SCORE_FIXED, np.int32)
    maxima = dict(scaled_covariance=0, shifted_covariance=0, lane_score=0,
                  left_scaled_variance=0,
                  inv_sqrt_code=int(left_inv_sqrt_code.max()))

    for (candidate_index, disparity, scaled_covariance,
         _shifted_right_scaled_variance, candidate_valid) in \
            _iterate_disparities(stats, params):
        # Drop the low-order bits of C so the lane multiplier stays narrow.
        # (>> on a negative int64 is an arithmetic shift, as in hardware.)
        shifted_covariance = scaled_covariance >> cfg.cov_shift

        # Lane multiplier: covariance times 1/sqrt(VR) of the right pixel
        # (y, x - d). Dividing by sqrt(VR) is thus replaced by a multiply.
        lane_score = ((shifted_covariance
                       * _shift_columns_right(right_inv_sqrt_code, disparity))
                      >> cfg.score_shift)

        if candidate_valid.any():
            largest_score = int(np.abs(lane_score[candidate_valid]).max())
            if largest_score >= 2 ** 31 - 1:
                raise OverflowError(
                    f"lane score does not fit int32 at disparity {disparity}")
            maxima["scaled_covariance"] = max(
                maxima["scaled_covariance"],
                int(np.abs(scaled_covariance[candidate_valid]).max()))
            maxima["shifted_covariance"] = max(
                maxima["shifted_covariance"],
                int(np.abs(shifted_covariance[candidate_valid]).max()))
            maxima["lane_score"] = max(maxima["lane_score"], largest_score)

        left_ref_score_volume[candidate_index] = np.where(
            candidate_valid, lane_score, INVALID_SCORE_FIXED)

        # Right-referenced score of right pixel xr = x - d: same covariance,
        # but the common factor is now 1/sqrt(VR(xr)), so candidates are
        # weighted with the LEFT pixel's code at x = xr + d.
        right_ref_lane_score = ((shifted_covariance[:, disparity:]
                                 * left_inv_sqrt_code[:, disparity:])
                                >> cfg.score_shift)
        right_ref_score_volume[candidate_index, :, :width - disparity] = \
            np.where(candidate_valid[:, disparity:], right_ref_lane_score,
                     INVALID_SCORE_FIXED)

    maxima["left_scaled_variance"] = (
        int(stats.left_scaled_variance[left_has_texture].max())
        if left_has_texture.any() else 0)

    # ---- STEP 3: winner-take-all -------------------------------------------
    (best_index, best_score, score_prev, score_next,
     second_best_score) = _select_best_candidate(
        left_ref_score_volume, np.int32(INVALID_SCORE_FIXED))
    integer_disparity = best_index + params.min_disparity

    # ---- STEP 4: rejection tests -------------------------------------------
    no_texture = ~left_has_texture
    outside_border = ~stats.interior_mask
    no_candidate = (best_score == INVALID_SCORE_FIXED) & ~no_texture

    # Thresholds on the real ZNCC scale become integer thresholds on
    # lane_score * left_inv_sqrt_code (see the module docstring).
    threshold_scale_bits = (2 * cfg.inv_sqrt_frac_bits
                            - cfg.cov_shift - cfg.score_shift)
    score_threshold = int(round(params.min_score * 2.0 ** threshold_scale_bits))
    margin_threshold = int(round(params.min_score_margin
                                 * 2.0 ** threshold_scale_bits))

    best_score_wide = best_score.astype(np.int64)       # avoid int32 overflow
    # One multiplication per PIXEL by the left factor recovers the ZNCC scale.
    low_score = ((best_score_wide * left_inv_sqrt_code < score_threshold)
                 & ~no_texture & ~no_candidate)
    ambiguous = (((best_score_wide - second_best_score.astype(np.int64))
                  * left_inv_sqrt_code) < margin_threshold)
    left_right_failed = _left_right_inconsistent(
        _right_referenced_disparity(right_ref_score_volume,
                                    np.int32(INVALID_SCORE_FIXED),
                                    params.min_disparity),
        integer_disparity, params.lr_tolerance)

    # ---- STEP 5: sub-pixel refinement in integer arithmetic ----------------
    # offset = (next - prev) / (2 * (2*best - prev - next)) in pixels.
    # It is computed in units of 2^-subpixel_frac_bits with round-half-up.
    frac_bits = cfg.subpixel_frac_bits
    disparity_fixed = integer_disparity.astype(np.int64) << frac_bits
    if params.subpixel:
        can_refine = ((best_index > 0) & (best_index < num_candidates - 1)
                      & (score_prev != INVALID_SCORE_FIXED)
                      & (score_next != INVALID_SCORE_FIXED)
                      & ~no_candidate)
        prev_wide = score_prev.astype(np.int64)
        next_wide = score_next.astype(np.int64)
        # Twice the peak curvature; strictly positive wherever can_refine
        # holds because the winner beats its previous neighbour strictly.
        curvature_twice = 2 * (2 * best_score_wide - prev_wide - next_wide)
        curvature_twice = np.where(can_refine, curvature_twice, 1)  # avoid /0
        slope = next_wide - prev_wide
        # round(slope * 2^frac_bits / curvature_twice) with round-half-up.
        offset_fixed = np.floor_divide(
            2 * slope * (1 << frac_bits) + curvature_twice,
            2 * curvature_twice)
        # The true offset is within +-0.5 pixel; clip as a safeguard.
        offset_fixed = np.clip(offset_fixed,
                               -(1 << (frac_bits - 1)), 1 << (frac_bits - 1))
        disparity_fixed += np.where(can_refine, offset_fixed, 0)

    status_map = _build_status_map((height, width), [
        (STATUS_LEFT_RIGHT, left_right_failed),
        (STATUS_AMBIGUOUS, ambiguous),
        (STATUS_LOW_SCORE, low_score),
        (STATUS_NO_CANDIDATE, no_candidate),
        (STATUS_TEXTURE, no_texture),
        (STATUS_BORDER, outside_border)])

    disparity_map = (disparity_fixed / float(1 << frac_bits)).astype(np.float32)
    disparity_map[status_map != STATUS_OK] = np.nan
    # Approximate ZNCC of the winner, for inspection only.
    score_map = (best_score_wide * left_inv_sqrt_code
                 / 2.0 ** threshold_scale_bits).astype(np.float32)
    if observed_maxima is not None:
        observed_maxima.update(maxima)
    return disparity_map, score_map, status_map


# ----------------------------------------------------------------------------
# Comparison, bit-width report, data loading, command line
# ----------------------------------------------------------------------------
def compare_disparity_maps(disparity_float, disparity_fixed):
    """Agreement between the float and the fixed-point results."""
    valid_float = np.isfinite(disparity_float)
    valid_fixed = np.isfinite(disparity_fixed)
    valid_in_both = valid_float & valid_fixed
    abs_error = np.abs(disparity_float[valid_in_both]
                       - disparity_fixed[valid_in_both])
    has_error_data = abs_error.size > 0
    return dict(
        valid_pixels_float=int(valid_float.sum()),
        valid_only_in_float=int((valid_float & ~valid_fixed).sum()),
        valid_only_in_fixed=int((valid_fixed & ~valid_float).sum()),
        mask_disagreement_percent=(
            100.0 * (valid_float ^ valid_fixed).sum() / max(valid_float.sum(), 1)),
        mean_abs_error_px=float(abs_error.mean()) if has_error_data else np.nan,
        p99_9_abs_error_px=(float(np.percentile(abs_error, 99.9))
                            if has_error_data else np.nan),
        max_abs_error_px=float(abs_error.max()) if has_error_data else np.nan)


def print_bit_width_report(observed_maxima, params):
    """Bits needed at the main datapath nodes, from the observed maxima."""
    window_area = params.window_size ** 2
    rows = [  # (description, largest magnitude, is_signed)
        ("window sum of pixels", 255 * window_area, False),
        ("window sum of products (SLR, SLL)", 255 * 255 * window_area, False),
        ("C = N*SLR - SL*SR (signed)",
         observed_maxima["scaled_covariance"], True),
        ("VL = N*SLL - SL^2", observed_maxima["left_scaled_variance"], False),
        ("C >> cov_shift (signed)", observed_maxima["shifted_covariance"], True),
        ("1/sqrt(V) code", observed_maxima["inv_sqrt_code"], False),
        ("lane score (signed)", observed_maxima["lane_score"], True)]
    print("\nBit widths needed (observed on this data; add margin):")
    for description, largest, is_signed in rows:
        bits = int(largest).bit_length() + int(is_signed)
        print(f"  {description:36s} max={largest:>14d}  bits={bits}")

def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[1])
    parser.add_argument("--bag", default="imgbag", help="rosbag2 directory")
    parser.add_argument("--scale", type=float, default=0.25,
                        help="image scale factor (e.g. 0.25)")
    parser.add_argument("--n", type=int, default=5, help="max image pairs")
    parser.add_argument("--every", type=int, default=1,
                        help="use one stereo pair every N")
    parser.add_argument("--sweep", action="store_true",
                        help="sweep fixed-point bit widths on the first pair")
    args = parser.parse_args()

    params = MatchingParams()
    fixed_config = FixedPointConfig()

    i = 0

    for left_image, right_image in read_bag(args.bag, args.scale,
                                            args.every, args.n):
        disparity_float, _, _ = ncc_disparity_float(left_image, right_image, params)
        observed_maxima = {}
        disparity_fixed, _, _ = ncc_disparity_fixed(
            left_image, right_image, params, fixed_config, observed_maxima)
        result = compare_disparity_maps(disparity_float, disparity_fixed)
        print(f"{i}: valid(float)={result['valid_pixels_float']}  "
              f"mask disagree={result['mask_disagreement_percent']:.3f}%  "
              f"mean|dd|={result['mean_abs_error_px']:.4f}px  "
              f"p99.9={result['p99_9_abs_error_px']:.3f}  "
              f"max={result['max_abs_error_px']:.3f}")

        if False:
            print_bit_width_report(observed_maxima, params)
            if args.sweep:
                print("\nSweep -> mask disagreement %, mean |disparity error| px")
                for inv_sqrt_bits in (18, 22, 26):
                    for cov_shift in (6, 8, 10, 12):
                        for score_shift in (6, 10):
                            config = FixedPointConfig(inv_sqrt_bits, cov_shift,
                                                      score_shift, 3)
                            try:
                                sweep_result = compare_disparity_maps(
                                    disparity_float,
                                    ncc_disparity_fixed(left_image, right_image,
                                                        params, config)[0])
                                print(f"  inv_sqrt_bits={inv_sqrt_bits} "
                                      f"cov_shift={cov_shift:2d} "
                                      f"score_shift={score_shift:2d}: "
                                      f"{sweep_result['mask_disagreement_percent']:.3f}%  "
                                      f"{sweep_result['mean_abs_error_px']:.4f}")
                            except OverflowError as error:
                                print(f"  inv_sqrt_bits={inv_sqrt_bits} "
                                      f"cov_shift={cov_shift:2d} "
                                      f"score_shift={score_shift:2d}: {error}")
        i += 1


if __name__ == "__main__":
    main()
