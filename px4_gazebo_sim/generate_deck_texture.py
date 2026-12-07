#!/usr/bin/env python3
"""Generate and verify Daloft AprilTag-only rover deck and ground QR landing pad textures.

1. Rover deck (models/daloft_rover/materials/textures/deck_markers.png):
   - Physical dimensions: 1.80 m (U) x 1.40 m (V) at 1200 px/m (2160 x 1680 px)
   - ONLY AprilTag 36h11 ID 0 (0.50 m x 0.50 m core + white quiet zone) centered at (0, 0)
   - No QR code on the rover.

2. Ground QR Landing Pad (models/daloft_qr_pad/materials/textures/qr_pad.png):
   - Physical dimensions: 1.40 m x 1.40 m at 1200 px/m (1680 x 1680 px)
   - Centered high-contrast QR code ("DALOFT-ROVER-DECK"), 0.60 m x 0.60 m black region + quiet zone
   - Placed along the rover's circular path inside the grid area.
"""
from pathlib import Path
import sys

import cv2
import numpy as np
import qrcode

ROOT = Path(__file__).resolve().parent
ROVER_TEX_OUT = ROOT / "models" / "daloft_rover" / "materials" / "textures" / "deck_markers.png"
QR_PAD_TEX_OUT = ROOT / "models" / "daloft_qr_pad" / "materials" / "textures" / "qr_pad.png"
COMPANION_DIR = ROOT.parent / "companion"
if str(COMPANION_DIR) not in sys.path:
    sys.path.insert(0, str(COMPANION_DIR))

from pose_estimator import MarkerPoseEstimator  # noqa: E402

PX_PER_M = 1200
DECK_W_M = 1.80
DECK_H_M = 1.40
IMG_W = int(round(DECK_W_M * PX_PER_M))  # 2160
IMG_H = int(round(DECK_H_M * PX_PER_M))  # 1680

PAD_SIZE_M = 1.40
PAD_PX = int(round(PAD_SIZE_M * PX_PER_M))  # 1680


def _make_apriltag_patch(tag_id: int, size_px: int, quiet_px: int) -> np.ndarray:
    """Create crisp AprilTag 36h11 image with white quiet zone."""
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    core_px = size_px - 2 * quiet_px
    raw = cv2.aruco.generateImageMarker(dictionary, tag_id, 8)
    tag_core = cv2.resize(raw, (core_px, core_px), interpolation=cv2.INTER_NEAREST)
    patch = np.full((size_px, size_px), 245, dtype=np.uint8)
    patch[quiet_px : quiet_px + core_px, quiet_px : quiet_px + core_px] = tag_core
    return cv2.cvtColor(patch, cv2.COLOR_GRAY2BGR)


def _make_qr_patch(payload: str, black_size_px: int, quiet_px: int) -> np.ndarray:
    """Create crisp QR code with exact black-region physical size and generous quiet zone."""
    qr = qrcode.QRCode(
        version=None,
        error_correction=qrcode.constants.ERROR_CORRECT_H,
        box_size=16,
        border=0,
    )
    qr.add_data(payload)
    qr.make(fit=True)
    pil_img = qr.make_image(fill_color="black", back_color=(245, 245, 245)).convert("RGB")
    arr_bgr = cv2.cvtColor(np.array(pil_img, dtype=np.uint8), cv2.COLOR_RGB2BGR)
    core = cv2.resize(arr_bgr, (black_size_px, black_size_px), interpolation=cv2.INTER_NEAREST)
    total = black_size_px + 2 * quiet_px
    patch = np.full((total, total, 3), 245, dtype=np.uint8)
    patch[quiet_px : quiet_px + black_size_px, quiet_px : quiet_px + black_size_px] = core
    return patch


def _paste_centered(canvas: np.ndarray, patch: np.ndarray, u_m: float, v_m: float) -> None:
    ch, cw = canvas.shape[:2]
    ph, pw = patch.shape[:2]
    cx = int(round(cw / 2.0 + u_m * PX_PER_M))
    cy = int(round(ch / 2.0 - v_m * PX_PER_M))
    x0 = cx - pw // 2
    y0 = cy - ph // 2
    if x0 < 0 or y0 < 0 or x0 + pw > cw or y0 + ph > ch:
        raise ValueError(f"Patch at ({u_m}, {v_m}) exceeds canvas bounds")
    canvas[y0 : y0 + ph, x0 : x0 + pw] = patch


def _generate_rover_deck() -> np.ndarray:
    # Off-white matte deck (242 avoids specular clipping under Gazebo directional sun)
    canvas = np.full((IMG_H, IMG_W, 3), 242, dtype=np.uint8)
    border = 28
    cv2.rectangle(canvas, (border, border), (IMG_W - border, IMG_H - border), (48, 56, 68), 10)
    cv2.rectangle(canvas, (border + 18, border + 18), (IMG_W - border - 18, IMG_H - border - 18), (185, 192, 200), 3)

    # ONLY AprilTag 36h11 ID 0: exact 0.50 m core + 0.08 m quiet zone centered at (0, 0)
    tag0_patch = _make_apriltag_patch(tag_id=0, size_px=int(round(0.66 * PX_PER_M)), quiet_px=int(round(0.08 * PX_PER_M)))
    _paste_centered(canvas, tag0_patch, u_m=0.0, v_m=0.0)

    # Subtle forward heading arrow pointing toward +V (rover forward)
    pts = np.array([[IMG_W // 2, 70], [IMG_W // 2 - 42, 130], [IMG_W // 2 + 42, 130]], dtype=np.int32)
    cv2.fillPoly(canvas, [pts], (35, 95, 180))

    ROVER_TEX_OUT.parent.mkdir(parents=True, exist_ok=True)
    if not cv2.imwrite(str(ROVER_TEX_OUT), canvas):
        raise RuntimeError(f"Failed to write {ROVER_TEX_OUT}")
    return canvas


def _generate_qr_pad() -> np.ndarray:
    canvas = np.full((PAD_PX, PAD_PX, 3), 244, dtype=np.uint8)
    # High-visibility landing pad perimeter (dark slate outer border + amber inner ring)
    cv2.rectangle(canvas, (22, 22), (PAD_PX - 22, PAD_PX - 22), (35, 42, 52), 26)
    cv2.rectangle(canvas, (64, 64), (PAD_PX - 64, PAD_PX - 64), (25, 165, 240), 16)

    # Centered 0.60 m x 0.60 m QR code + 0.10 m quiet zone
    qr_patch = _make_qr_patch("DALOFT-ROVER-DECK", int(round(0.60 * PX_PER_M)), int(round(0.10 * PX_PER_M)))
    _paste_centered(canvas, qr_patch, u_m=0.0, v_m=0.0)

    QR_PAD_TEX_OUT.parent.mkdir(parents=True, exist_ok=True)
    if not cv2.imwrite(str(QR_PAD_TEX_OUT), canvas):
        raise RuntimeError(f"Failed to write {QR_PAD_TEX_OUT}")
    return canvas


def generate_and_verify() -> tuple[Path, Path]:
    rover_canvas = _generate_rover_deck()
    qr_canvas = _generate_qr_pad()

    det_params = cv2.aruco.DetectorParameters()
    det_params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    aruco_det = cv2.aruco.ArucoDetector(dictionary, det_params)
    qr_det = cv2.QRCodeDetector()

    # 1. Verify rover deck has ONLY AprilTag ID 0 (no QR code)
    est = MarkerPoseEstimator(tag_edge_m=0.50, qr_edge_m=0.60, inner_tag_id=None)
    res_rover = est.detect_and_estimate(
        rover_canvas, aruco_det, qr_det, 0, "DALOFT-ROVER-DECK",
        gimbal_pitch_deg=-90.0, allow_standalone_qr=True,
    )
    if not (res_rover["tag_ok"] and res_rover["active_tag_id"] == 0 and not res_rover["qr_ok"]):
        raise RuntimeError(f"Rover AprilTag-only self-check failed: {res_rover}")

    # 2. Verify 10 m altitude synthetic AprilTag detection on rover
    small_rover = cv2.resize(rover_canvas, (135, 105), interpolation=cv2.INTER_AREA)
    frame_10m = np.full((720, 1280, 3), 120, dtype=np.uint8)
    frame_10m[300:405, 570:705] = small_rover
    res_10m = est.detect_and_estimate(frame_10m, aruco_det, qr_det, 0, "DALOFT-ROVER-DECK", gimbal_pitch_deg=-45.0)
    if not res_10m["tag_ok"]:
        raise RuntimeError(f"10m altitude synthetic decode failed for rover AprilTag 0: {res_10m}")

    # 3. Verify ground QR pad has ONLY QR code (no AprilTag) and decodes cleanly at 6 m altitude
    res_qr = est.detect_and_estimate(
        qr_canvas, aruco_det, qr_det, 0, "DALOFT-ROVER-DECK",
        gimbal_pitch_deg=-90.0, allow_standalone_qr=True,
    )
    if not (res_qr["qr_ok"] and not res_qr["tag_ok"]):
        raise RuntimeError(f"Ground QR pad self-check failed: {res_qr}")

    # At 6 m altitude (750 px focal length), 1.40 m pad is ~175 x 175 px
    small_qr = cv2.resize(qr_canvas, (175, 175), interpolation=cv2.INTER_AREA)
    frame_6m = np.full((720, 1280, 3), 120, dtype=np.uint8)
    frame_6m[270:445, 550:725] = small_qr
    res_qr_6m = est.detect_and_estimate(
        frame_6m, aruco_det, qr_det, 0, "DALOFT-ROVER-DECK",
        gimbal_pitch_deg=-90.0, allow_standalone_qr=True,
    )
    if not res_qr_6m["qr_ok"]:
        raise RuntimeError(f"6m altitude synthetic decode failed for ground QR pad: {res_qr_6m}")

    print(
        f"Verified rover AprilTag-only texture ({ROVER_TEX_OUT}, margin_10m={res_10m['decision_margin']}) "
        f"and ground QR pad texture ({QR_PAD_TEX_OUT}, 6m_qr_ok={res_qr_6m['qr_ok']})"
    )
    return ROVER_TEX_OUT, QR_PAD_TEX_OUT


if __name__ == "__main__":
    generate_and_verify()
