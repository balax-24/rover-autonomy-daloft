"""Interactive camera intrinsics calibration tool for SIYI A8 Mini / bench cameras."""
import argparse
import json
from pathlib import Path


def calibrate_from_frames(frames, board_cols: int, board_rows: int, square_mm: float):
    import cv2
    import numpy as np

    objp = np.zeros((board_cols * board_rows, 3), np.float32)
    objp[:, :2] = np.mgrid[0:board_cols, 0:board_rows].T.reshape(-1, 2) * (square_mm / 1000.0)
    objpoints = []
    imgpoints = []
    img_size = None

    for frame in frames:
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
        img_size = (gray.shape[1], gray.shape[0])
        found, corners = cv2.findChessboardCorners(gray, (board_cols, board_rows), None)
        if found:
            criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
            refined = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
            objpoints.append(objp)
            imgpoints.append(refined)

    if len(objpoints) < 8:
        raise RuntimeError(f"Need at least 8 valid checkerboard detections; got {len(objpoints)}")
    rms, mtx, dist, _, _ = cv2.calibrateCamera(objpoints, imgpoints, img_size, None, None)
    return {
        "rms_reproj_px": round(float(rms), 4),
        "image_size": list(img_size),
        "camera_matrix": [[round(float(v), 4) for v in row] for row in mtx.tolist()],
        "dist_coeffs": [round(float(v), 6) for v in dist.flatten().tolist()],
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", required=True, help="RTSP URL, camera index (e.g. 0), or directory of images")
    parser.add_argument("--config", "--save-config", dest="config", type=Path, default=Path("config.local.json"), help="JSON config to update")
    parser.add_argument("--cols", type=int, default=9, help="Inner chessboard columns")
    parser.add_argument("--rows", type=int, default=6, help="Inner chessboard rows")
    parser.add_argument("--square-mm", type=float, default=25.0, help="Square edge in mm")
    parser.add_argument("--samples", type=int, default=18, help="Target valid samples from live stream")
    args = parser.parse_args()

    import cv2

    src_path = Path(args.source)
    frames = []
    if src_path.is_dir():
        for p in sorted(src_path.glob("*")):
            img = cv2.imread(str(p))
            if img is not None:
                frames.append(img)
    else:
        cap = cv2.VideoCapture(int(args.source) if args.source.isdigit() else args.source)
        if not cap.isOpened():
            raise SystemExit(f"Cannot open camera source: {args.source}")
        print(f"Capturing {args.samples} checkerboard views; move board across angles/corners...")
        try:
            while len(frames) < args.samples:
                ok, frame = cap.read()
                if not ok:
                    continue
                gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                found, _ = cv2.findChessboardCorners(gray, (args.cols, args.rows), None)
                if found:
                    frames.append(frame)
                    print(f"  Captured {len(frames)}/{args.samples}")
        finally:
            cap.release()

    cal = calibrate_from_frames(frames, args.cols, args.rows, args.square_mm)
    print("Calibration result:", json.dumps(cal, indent=2))
    if args.config.is_file():
        cfg = json.loads(args.config.read_text(encoding="utf-8-sig"))
        cfg["camera_calibration"] = cal
        args.config.write_text(json.dumps(cfg, indent=2) + "\n", encoding="utf-8")
        print(f"Updated camera_calibration in {args.config}")


if __name__ == "__main__":
    main()
