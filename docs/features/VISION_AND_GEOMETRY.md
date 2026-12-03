# Feature Spec: Vision, SIYI A8 Mini Gimbal, 3D PnP Pose & Geometry

**Source Modules:** [`inputs.py`](../../companion/inputs.py), [`pose_estimator.py`](../../companion/pose_estimator.py), [`siyi_gimbal.py`](../../companion/siyi_gimbal.py), [`server.py`](../../companion/server.py), [`config.example.json`](../../companion/config.example.json)

## 1. Camera Ingestion & Frozen-Frame Guard
- **Source Resolution:** Reads `DALOFT_RTSP_URL` env var first, falling back to `config["camera"]` (`rtsp://...` for SIYI A8 Mini via FFmpeg or single-digit index e.g. `"0"` for USB bench cameras).
- **Frozen-Stream Detection (`F-02`):** Computes an `8-byte` `blake2b` digest on `frame[::16, ::16]`. If identical bytes repeat longer than `camera_timeout_s` (`1.5 s`), `vision(..., frozen=True)` marks `camera_ok = False`, sets `camera_frozen = True`, and aborts/latches out active pursuit.
- **Preview Feed:** Encodes a `<= 640 px` JPEG at `2 Hz` (`GET /api/preview.jpg`, `503` when expired).

## 2. Marker Detection: Classical OpenCV + Optional YOLOv8 ROI
- **Works With or Without a Trained Model:**
  - When `yolo_model_path` is empty (default), `MarkerPoseEstimator` runs **`cv2.aruco.ArucoDetector(DICT_APRILTAG_36h11)`** and **`cv2.QRCodeDetector()`** directly on full-res frames—ideal for bench testing and close/large markers without needing GPU-trained weights.
  - When `yolo_model_path` points to a trained `.pt` / `.onnx` model from [`train_yolov8.py`](../../training/train_yolov8.py), YOLOv8 proposes marker ROIs first and high-resolution `ArucoDetector` / `QRCodeDetector` decodes inside the crop for longer-range/motion-blur resilience.
- **Same-Deck Association:** QR payload (`DALOFT-ROVER-DECK`) is accepted **only** when the designated AprilTag is detected in the same frame.

## 3. SIYI A8 Mini Gimbal UDP Driver (`siyi_gimbal.py`)
- Communicates over UDP (`siyi_host:siyi_port`, default `192.168.144.25:37260`) using CRC-16/XMODEM framed commands:
  - Queries live gimbal yaw/pitch/roll (`0x0D`) at `5 Hz`.
  - Commands pitch (`0x0E`): `-45.0°` during `searching` / `following`, automatically pitching to `-90.0°` nadir when entering `align` / `descend`.
  - Falls back cleanly to `default_gimbal_pitch_deg` when testing with a USB camera or SITL where SIYI UDP is absent.

## 4. Calibrated 3D Pose (`cv2.solvePnP`) & Partial Geometry Store
- Computes metric 3D target position via `SOLVEPNP_IPPE_SQUARE` using `tag_edge_mm` (`200 mm` default) / `qr_edge_mm` (`400 mm` default) and transforms camera optical `(X right, Y down, Z forward)` to UAV body FRD (`Forward, Right, Down`) using live gimbal pitch.
- Loads `camera_calibration` (`camera_matrix`, `dist_coeffs`) from config when calibrated (`pose_calibrated: true`); otherwise computes a pinhole estimate from `hfov_deg` (`81°`) and flags `pose_calibrated: false` (`[UNCAL]`) on the GCS HUD.
- Persists any non-empty subset of `GEOMETRY_FIELDS` (`tag_edge_mm`, `qr_edge_mm`, `deck_length_mm`, `deck_width_mm`, `deck_height_mm`) in SQLite (`geometry.local.sqlite`), so operators can save `tag_edge_mm` alone or all five dimensions.
