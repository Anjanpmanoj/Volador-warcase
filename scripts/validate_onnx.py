#!/usr/bin/env python3

"""
validate_onnx.py

Validates an exported YOLOv11 ONNX model before deployment.

Checks:
1. ONNX model integrity
2. Model metadata
3. CUDA execution provider
4. PT inference
5. ONNX inference
6. Save prediction images

Author:
Tank AI
"""

from pathlib import Path
import sys

import cv2
import onnx
import onnxruntime as ort

from ultralytics import YOLO


# --------------------------------------------------------
# Configuration
# --------------------------------------------------------

PT_MODEL = "models/tank_detector_v1_best.pt"
ONNX_MODEL = "models/tank_detector_v1_best.onnx"

TEST_IMAGES = "test_images"

PT_OUTPUT = "validation/pt_predictions"
ONNX_OUTPUT = "validation/onnx_predictions"


# --------------------------------------------------------
# Helpers
# --------------------------------------------------------

def banner(msg):

    print("\n" + "=" * 70)
    print(msg)
    print("=" * 70)


# --------------------------------------------------------
# Verify files
# --------------------------------------------------------

banner("Checking files")

for f in [PT_MODEL, ONNX_MODEL]:

    if not Path(f).exists():

        print(f"Missing: {f}")
        sys.exit(1)

print("Models found")


# --------------------------------------------------------
# Verify ONNX
# --------------------------------------------------------

banner("Checking ONNX")

model = onnx.load(ONNX_MODEL)

onnx.checker.check_model(model)

print("ONNX checker PASSED")

print("\nInputs")

for i in model.graph.input:

    print(i.name)

print("\nOutputs")

for o in model.graph.output:

    print(o.name)


# --------------------------------------------------------
# Runtime
# --------------------------------------------------------

banner("ONNX Runtime")

providers = ort.get_available_providers()

print(providers)

preferred = []

available = ort.get_available_providers()

if "CUDAExecutionProvider" in available:
    preferred.append("CUDAExecutionProvider")

preferred.append("CPUExecutionProvider")

session = ort.InferenceSession(
    ONNX_MODEL,
    providers=preferred
)

print("\nAvailable Providers:")
print(available)

print("\nUsing Providers:")
print(session.get_providers())

# --------------------------------------------------------
# Load PT model
# --------------------------------------------------------

banner("Loading PyTorch model")

pt_model = YOLO(PT_MODEL)

print("Loaded")


# --------------------------------------------------------
# Find images
# --------------------------------------------------------

images = []

for ext in ("*.jpg", "*.jpeg", "*.png"):

    images.extend(Path(TEST_IMAGES).glob(ext))

if len(images) == 0:

    print("No images found")

    sys.exit(1)

print(f"Images found: {len(images)}")


# --------------------------------------------------------
# PT inference
# --------------------------------------------------------

banner("Running PyTorch")

Path(PT_OUTPUT).mkdir(parents=True, exist_ok=True)

for img in images:

    results = pt_model.predict(

        source=str(img),

        save=True,

        project="validation",

        name="pt_predictions",

        exist_ok=True,

        imgsz=640,

        conf=0.25
    )

print("PT complete")


# --------------------------------------------------------
# ONNX inference
# --------------------------------------------------------

banner("Running ONNX")

onnx_model = YOLO(ONNX_MODEL)

Path(ONNX_OUTPUT).mkdir(parents=True, exist_ok=True)

for img in images:

    results = onnx_model.predict(

        source=str(img),

        task="detect",

        device="cpu",          # Force CPU inference

        save=True,

        project="validation",

        name="onnx_predictions",

        exist_ok=True,

        imgsz=640,

        conf=0.25,

        verbose=False

    )

print("ONNX complete")

print("\nValidation complete. Check the validation folder for results.")