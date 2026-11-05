Run from repo root, for example:
    python -m vision.cube_detection --source webcam --model best.pt
    python -m vision.cube_detection --source image --file sample.jpg --model yolo11n.pt


# YOLO cube detection prototype
This is an isolated perception test, does not produce field-frame positions

## Laptop setup
From the repository root, create and activate a Python virtual environment, then install:
```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install ultralytics opencv-python
```

Laptop webcam test using a general pretrained model (downloads weights on first run):
```bash
python -m vision.cube_detection --source webcam --model yolo11n.pt
```

Static image test:
```bash
python -m vision.cube_detection --source image --file your_photo.jpg --model yolo11n.pt --save result.jpg
```

Custom cube model (once trained/available):
```bash
python -m vision.cube_detection --source webcam --model /path/to/best.pt --target-color red
```

## ZED-X / Jetson lab test
Install a Jetson-compatible PyTorch/Ultralytics environment and the appropriate ZED SDK/Python API for the Jetson and camera first. Then run:
```bash
python -m vision.cube_detection --source zed --model /path/to/best.pt
```

ZED mode is not hardware-validated. The `pyzed.sl` import is deferred until ZED mode is selected. Depth is deliberately disabled for this first-stage test.

## Interface note
The current `command_center.types.Detection` represents field-frame `(x,y,z)` coordinates in meters. This prototype returns `PixelDetection` (image pixels) instead. Do NOT feed those pixel values into Search or drone flight control; a later integration needs a ZED depth measurement and a camera-to-field-frame transform, with timestamp and validity checks.

## Custom Foam Cube Detection

The general pretrained YOLO model does not reliably identify our four foam cube colors, need to collect and label images of the actual cubes (red, blue, yellow, black), train a custom YOLO model, and evaluate detection accuracy using both target and decoy cubes.

Once trained, run:
python -m vision.cube_detection --source zed --model /path/to/best.pt --target-color red

Replace red with the desired target color.

Run isolated parser tests from repository root: `python -m pytest tests/test_cube_detection.py -v`.
