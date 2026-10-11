#!/usr/bin/env python3

"""
Export YOLOv11 armored vehicle model to ONNX.

Author: Tank AI
"""

import sys
from pathlib import Path
from ultralytics import YOLO

MODEL_PATH = Path("models/armored_vehicle_v2_best.pt")
OUTPUT_PATH = Path("models/armored_vehicle_v2_best.onnx")


def main():

    print("=" * 70)
    print("YOLOv11 -> ONNX Export")
    print("=" * 70)

    if not MODEL_PATH.exists():
        print(f"\nERROR: Model not found:\n{MODEL_PATH}")
        sys.exit(1)

    print(f"\nLoading model:\n{MODEL_PATH}")

    model = YOLO(str(MODEL_PATH))

    print("\nExporting...")

    model.export(
        format="onnx",
        opset=16,
        imgsz=640,
        batch=1,
        dynamic=False,
        simplify=True
    )

    if not OUTPUT_PATH.exists():
        print("\nERROR: Export failed.")
        sys.exit(1)

    print("\n========================================")
    print("EXPORT SUCCESS")
    print("========================================")

    print(f"Saved ONNX model:\n{OUTPUT_PATH}")
    print(f"Size : {OUTPUT_PATH.stat().st_size / (1024 * 1024):.2f} MB")


if __name__ == "__main__":
    main()
