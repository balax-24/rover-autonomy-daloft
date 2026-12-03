"""Train/export the Daloft single YOLOv8 detector.

Expected classes, in order: rover_apriltag, landing_qr.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

EXPECTED_CLASSES = ["rover_apriltag", "landing_qr"]


def check_dataset(data_file: Path) -> None:
    try:
        import yaml
    except ImportError as exc:
        raise RuntimeError("PyYAML is missing; run run_training_yolov8.bat first.") from exc

    if not data_file.is_file():
        raise FileNotFoundError(f"Dataset config not found: {data_file}")
    config = yaml.safe_load(data_file.read_text(encoding="utf-8"))
    if not isinstance(config, dict):
        raise ValueError("data.yaml must contain a YAML mapping.")
    names = config.get("names")
    if isinstance(names, dict):
        names = [names.get(i, names.get(str(i))) for i in range(len(names))]
    if names != EXPECTED_CLASSES:
        raise ValueError(
            "Class names/order must be exactly: " + ", ".join(EXPECTED_CLASSES)
        )
    if config.get("nc", len(names)) != 2:
        raise ValueError("data.yaml nc must be 2.")

    root_value = config.get("path", data_file.parent)
    root = Path(root_value)
    if not root.is_absolute():
        root = (data_file.parent / root).resolve()
    for split in ("train", "val", "test"):
        split_value = config.get(split)
        if split == "test" and split_value is None:
            print("Note: no test split configured; test metrics will not be generated.")
            continue
        if split_value is None:
            raise ValueError(f"data.yaml is missing required '{split}' split.")
        split_path = Path(split_value)
        if not split_path.is_absolute():
            split_path = root / split_path
        if not split_path.exists():
            raise FileNotFoundError(f"{split} images path does not exist: {split_path}")


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--data", default="dataset/data.yaml")
    parser.add_argument("--project", default="work/runs")
    parser.add_argument("--name", default="daloft_yolov8")
    parser.add_argument("--model", default="yolov8n.pt")
    parser.add_argument("--epochs", type=int, default=100)
    parser.add_argument("--imgsz", type=int, default=416)
    parser.add_argument("--batch", type=int, default=-1)
    parser.add_argument("--device", default="0")
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--export-only", type=Path)
    parser.add_argument("--format", default="onnx", choices=("onnx", "ncnn"))
    args = parser.parse_args()

    try:
        from ultralytics import YOLO
        if args.export_only:
            weights = args.export_only
            if not weights.is_file():
                raise FileNotFoundError(f"Weights not found: {weights}")
            model = YOLO(str(weights))
            result = model.export(format=args.format, imgsz=args.imgsz, half=False)
            print(f"Exported deployment candidate: {result}")
            return 0

        data_file = Path(args.data).resolve()
        check_dataset(data_file)
        model = YOLO(args.model)
        results = model.train(
            data=str(data_file),
            epochs=args.epochs,
            imgsz=args.imgsz,
            batch=args.batch,
            device=args.device,
            workers=args.workers,
            project=args.project,
            name=args.name,
            exist_ok=False,
            patience=25,
            seed=42,
            deterministic=True,
            plots=True,
            save=True,
            val=True,
        )
        print(f"Training complete. Results: {results.save_dir}")
        print("Best weights:", Path(results.save_dir) / "weights" / "best.pt")
        return 0
    except Exception as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
