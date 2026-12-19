"""Outdoor marker detection (pupil-apriltags + tuned OpenCV + optional YOLOv8) and 3D PnP pose."""
import math
from pathlib import Path
from typing import Optional, Tuple


class MarkerPoseEstimator:
    """Computes metric 3D target pose in UAV body FRD frame with nested-tag & outdoor support."""

    def __init__(
        self,
        tag_edge_m: float = 0.20,
        qr_edge_m: float = 0.40,
        inner_tag_id: Optional[int] = None,
        inner_tag_edge_m: Optional[float] = None,
        hfov_deg: float = 81.0,
        calibration: Optional[dict] = None,
        yolo_model_path: Optional[str] = None,
        min_decision_margin: float = 18.0,
        tag_nthreads: int = 4,
        tag_quad_decimate: float = 1.0,
    ):
        self.tag_edge_m = float(tag_edge_m)
        self.qr_edge_m = float(qr_edge_m)
        self.inner_tag_id = inner_tag_id
        self.inner_tag_edge_m = float(inner_tag_edge_m) if inner_tag_edge_m else None
        self.hfov_deg = float(hfov_deg)
        self.min_decision_margin = float(min_decision_margin)
        self.tag_nthreads = max(1, int(tag_nthreads))
        self.tag_quad_decimate = max(1.0, float(tag_quad_decimate))
        self.calibration = calibration or {}
        self.calibrated = bool(
            isinstance(self.calibration.get("camera_matrix"), list)
            and len(self.calibration["camera_matrix"]) == 3
        )

        # Prefer pupil-apriltags (AprilTag 3 C library) for outdoor range/blur resilience
        self.pupil_detector = None
        self.detector_backend = "opencv-aruco"
        try:
            from pupil_apriltags import Detector
            self.pupil_detector = Detector(
                families="tag36h11",
                nthreads=self.tag_nthreads,
                quad_decimate=self.tag_quad_decimate,
                quad_sigma=0.4,
                refine_edges=True,
                decode_sharpening=0.25,
            )
            self.detector_backend = "pupil-apriltags"
        except Exception:
            self.pupil_detector = None

        self.yolo_model = None
        self.yolo_active = False
        if yolo_model_path and Path(yolo_model_path).is_file():
            try:
                from ultralytics import YOLO
                self.yolo_model = YOLO(yolo_model_path)
                self.yolo_active = True
            except Exception:
                self.yolo_model = None
                self.yolo_active = False

    def _camera_matrix(self, width: int, height: int):
        import numpy as np

        if self.calibrated:
            cam_mtx = np.array(self.calibration["camera_matrix"], dtype=np.float64)
            cal_size = self.calibration.get("image_size")
            if cal_size and (int(cal_size[0]), int(cal_size[1])) != (width, height):
                # stream/detect resolution differs from the calibration resolution
                sx, sy = width / float(cal_size[0]), height / float(cal_size[1])
                cam_mtx[0, :] *= sx
                cam_mtx[1, :] *= sy
            dist = np.array(self.calibration.get("dist_coeffs", [0.0] * 5), dtype=np.float64)
            return cam_mtx, dist
        fx = (width / 2.0) / math.tan(math.radians(self.hfov_deg / 2.0))
        cam_mtx = np.array([[fx, 0.0, width / 2.0], [0.0, fx, height / 2.0], [0.0, 0.0, 1.0]], dtype=np.float64)
        return cam_mtx, np.zeros((5, 1), dtype=np.float64)

    def _solve_square_pnp(self, corners_2d, edge_m: float, width: int, height: int) -> Optional[Tuple[float, float, float]]:
        import cv2
        import numpy as np

        half = edge_m / 2.0
        # OpenCV SOLVEPNP_IPPE_SQUARE requires corners in (-h,+h), (+h,+h), (+h,-h), (-h,-h) order
        obj_pts = np.array(
            [[-half, half, 0.0], [half, half, 0.0], [half, -half, 0.0], [-half, -half, 0.0]],
            dtype=np.float64,
        )
        img_pts = np.asarray(corners_2d, dtype=np.float64).reshape(4, 2)
        cam_mtx, dist = self._camera_matrix(width, height)
        flag = getattr(cv2, "SOLVEPNP_IPPE_SQUARE", cv2.SOLVEPNP_ITERATIVE)
        ok, _, tvec = cv2.solvePnP(obj_pts, img_pts, cam_mtx, dist, flags=flag)
        if not ok or float(tvec[2][0]) <= 0.05:
            return None
        return float(tvec[0][0]), float(tvec[1][0]), float(tvec[2][0])

    @staticmethod
    def cam_to_body_frd(tx: float, ty: float, tz: float, gimbal_pitch_deg: float) -> Tuple[float, float, float]:
        """Convert camera optical frame (X right, Y down, Z forward) to UAV FRD (Forward, Right, Down)."""
        theta = math.radians(-gimbal_pitch_deg)
        cp = math.cos(theta)
        sp = math.sin(theta)
        forward = tz * cp - ty * sp
        right = tx
        down = tz * sp + ty * cp
        return round(forward, 3), round(right, 3), round(down, 3)

    def _detect_tags_in_roi(self, roi, detector, target_ids: dict):
        """Return list of (tag_id, edge_m, corners_4x2, margin) in ROI coordinates."""
        import cv2

        found = []
        if self.pupil_detector is not None:
            gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY) if roi.ndim == 3 else roi
            for det in self.pupil_detector.detect(gray):
                tid = int(det.tag_id)
                margin = float(getattr(det, "decision_margin", 0.0))
                if tid in target_ids and margin >= self.min_decision_margin:
                    found.append((tid, target_ids[tid], det.corners.copy(), margin))
            if found:
                return found

        # Outdoor-tuned OpenCV ArUco fallback (+ CLAHE retry for harsh sunlight/shadows)
        for attempt_img in (roi, None):
            img_in = attempt_img
            if img_in is None:
                gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY) if roi.ndim == 3 else roi
                img_in = cv2.createCLAHE(clipLimit=2.5, tileGridSize=(8, 8)).apply(gray)
            corners, ids, _ = detector.detectMarkers(img_in)
            if ids is not None:
                flat = ids.flatten().tolist()
                for tid, edge_m in target_ids.items():
                    if tid in flat:
                        idx = flat.index(tid)
                        found.append((tid, edge_m, corners[idx][0].copy(), 50.0))
                if found:
                    return found
        return found

    def detect_and_estimate(
        self, image, detector, qr_decoder, tag_id: int, qr_payload: str,
        gimbal_pitch_deg: float = -45.0, zoom_level: float = 1.0,
        allow_standalone_qr: bool = False,
    ):
        """Return detection, nested-tag selection, and 3D FRD pose dictionary."""
        h, w = image.shape[:2]
        tag_ok = False
        qr_ok = False
        offset_norm = None
        tag_body_frd = None
        qr_body_frd = None
        active_tag_id = None
        decision_margin = None
        zoom_uncalibrated = abs(float(zoom_level) - 1.0) > 0.05

        target_ids = {int(tag_id): self.tag_edge_m}
        if self.inner_tag_id is not None and self.inner_tag_edge_m:
            target_ids[int(self.inner_tag_id)] = self.inner_tag_edge_m

        search_rois = [((0, 0), image)]
        if self.yolo_model is not None:
            try:
                results = self.yolo_model.predict(image, verbose=False, conf=0.35)
                crops = []
                for res in results:
                    if res.boxes is None:
                        continue
                    for box in res.boxes.xyxy.cpu().tolist():
                        x1, y1, x2, y2 = [int(v) for v in box]
                        pad = 24
                        x1, y1 = max(0, x1 - pad), max(0, y1 - pad)
                        x2, y2 = min(w, x2 + pad), min(h, y2 + pad)
                        if x2 > x1 + 16 and y2 > y1 + 16:
                            crops.append(((x1, y1), image[y1:y2, x1:x2]))
                if crops:
                    search_rois = crops + search_rois
            except Exception:
                pass

        for (ox, oy), roi in search_rois:
            candidates = self._detect_tags_in_roi(roi, detector, target_ids)
            if not candidates:
                continue
            # Prefer inner nested tag when visible close-up, else highest decision margin
            candidates.sort(key=lambda c: (1 if c[0] == self.inner_tag_id else 0, c[3]), reverse=True)
            tid, edge_m, pts, margin = candidates[0]
            pts[:, 0] += ox
            pts[:, 1] += oy
            cx = float(pts[:, 0].mean())
            cy = float(pts[:, 1].mean())
            offset_norm = (
                round((cx / max(1.0, float(w)) - 0.5) * 2.0, 3),
                round((cy / max(1.0, float(h)) - 0.5) * 2.0, 3),
            )
            if not zoom_uncalibrated:
                tvec = self._solve_square_pnp(pts, edge_m, w, h)
                if tvec is not None:
                    tag_body_frd = self.cam_to_body_frd(*tvec, gimbal_pitch_deg)
            tag_ok = True
            active_tag_id = tid
            decision_margin = round(margin, 1)
            break

        if tag_ok or allow_standalone_qr:
            try:
                payload, qr_pts, _ = qr_decoder.detectAndDecode(image)
            except Exception:
                payload, qr_pts = "", None
            if payload == qr_payload:
                qr_ok = True
                if qr_pts is not None and len(qr_pts) > 0:
                    pts_qr = qr_pts[0]
                    if offset_norm is None or allow_standalone_qr:
                        qcx = float(pts_qr[:, 0].mean())
                        qcy = float(pts_qr[:, 1].mean())
                        offset_norm = (
                            round((qcx / max(1.0, float(w)) - 0.5) * 2.0, 3),
                            round((qcy / max(1.0, float(h)) - 0.5) * 2.0, 3),
                        )
                    if not zoom_uncalibrated:
                        tvec_qr = self._solve_square_pnp(pts_qr, self.qr_edge_m, w, h)
                        if tvec_qr is not None:
                            qr_body_frd = self.cam_to_body_frd(*tvec_qr, gimbal_pitch_deg)

        return {
            "tag_ok": tag_ok,
            "qr_ok": qr_ok,
            "offset_norm": offset_norm,
            "tag_body_frd": tag_body_frd,
            "qr_body_frd": qr_body_frd,
            "active_tag_id": active_tag_id,
            "decision_margin": decision_margin,
            "detector_backend": self.detector_backend,
            "yolo_used": self.yolo_active,
            "pose_calibrated": self.calibrated and not zoom_uncalibrated,
        }
