# YOLO detection code draft (uses webcam, video, image, ZED input)

import argparse
from dataclasses import dataclass
from pathlib import Path

# Cube colors by command_center/types.py
CUBE_COLORS = frozenset({"red", "blue", "yellow", "black"})


@dataclass(frozen=True)
class PixelDetection:
    # Image-space detection, not a 3D position in field coordinates

    label: str # object type
    confidence: float # model confidence
    bbox: tuple[int, int, int, int]  # bounding box pixel coordinates (xmin, ymin, xmax, ymax)
    center_x: int # hori center
    center_y: int # vert center


def parse_detections(result, class_names, confidence=0.35, target_color=None):
    # Translate Ultralytics boxes into plain data for logging/testing -  raw predictions into pixelDetection objects
    detections = []
    for box in result.boxes:
        score = float(box.conf[0])
        label = str(class_names[int(box.cls[0])]).lower().strip()
        if score < confidence or (target_color and label != target_color):
            continue
        x1, y1, x2, y2 = (int(round(float(v))) for v in box.xyxy[0])
        detections.append(PixelDetection(label, score, (x1, y1, x2, y2),
                                         (x1 + x2) // 2, (y1 + y2) // 2))
    return detections


class Camera:
    # Returns OpenCV BGR frames from a webcam, file, or ZED left cam

    def __init__(self, source, filename=None, webcam_index=0):
        import cv2
        self.source = source
        self.capture = None
        self.zed = None
        self.image = None
        self.sl = None
        if source == "zed":
            # Delay import so normal laptop use does not need the ZED SDK
            import pyzed.sl as sl
            self.sl = sl
            self.zed = sl.Camera()
            params = sl.InitParameters()
            params.camera_resolution = sl.RESOLUTION.HD720
            params.depth_mode = sl.DEPTH_MODE.NONE  # detection-only prototype
            status = self.zed.open(params)
            if status != sl.ERROR_CODE.SUCCESS:
                raise RuntimeError(f"Cannot open ZED camera: {status}")
            self.zed_image = sl.Mat()
        elif source in ("webcam", "video"):
            self.capture = cv2.VideoCapture(webcam_index if source == "webcam" else filename)
            if not self.capture.isOpened():
                raise RuntimeError(f"Cannot open video input: {source}")
        elif source == "image":
            self.image = cv2.imread(filename)
            if self.image is None:
                raise RuntimeError(f"Cannot read image: {filename}")
        else:
            raise ValueError(f"Unsupported source: {source}")

    def read(self):
        import cv2
        if self.source == "zed":
            if self.zed.grab() != self.sl.ERROR_CODE.SUCCESS:
                return None
            self.zed.retrieve_image(self.zed_image, self.sl.VIEW.LEFT)
            return cv2.cvtColor(self.zed_image.get_data(), cv2.COLOR_BGRA2BGR)
        if self.source == "image":
            return self.image.copy()
        ok, frame = self.capture.read()
        return frame if ok else None

    def close(self):
        if self.capture is not None:
            self.capture.release()
        if self.zed is not None:
            self.zed.close()


def main():
    parser = argparse.ArgumentParser(description="Standalone YOLO camera test; no flight control")
    parser.add_argument("--source", choices=("webcam", "zed", "image", "video"), default="webcam")
    parser.add_argument("--file", help="Image or video path")
    parser.add_argument("--webcam-index", type=int, default=0)
    parser.add_argument("--model", default="best.pt", help="YOLO weights path")
    parser.add_argument("--conf", type=float, default=0.35)
    parser.add_argument("--target-color", choices=sorted(CUBE_COLORS), default=None)
    parser.add_argument("--save", help="Output image path when --source image")
    args = parser.parse_args()
    if not 0 <= args.conf <= 1:
        parser.error("--conf must be between 0 and 1")
    if args.source in ("image", "video") and not args.file:
        parser.error("--file is required for image and video inputs")

    import cv2
    from ultralytics import YOLO
    model = YOLO(args.model)
    print("[INFO] Model classes:", model.names)
    if not CUBE_COLORS.issubset({str(v).lower().strip() for v in model.names.values()}):
        print("[WARNING] Model does not define all four expected cube-color classes."
              " General detection can still be tested, but cube identification is unverified.")

    camera = Camera(args.source, args.file, args.webcam_index)
    try:
        while True:
            frame = camera.read()
            if frame is None:
                if args.source == "zed":
                    continue  # transient camera grab errors
                break
            result = model.predict(frame, conf=args.conf, verbose=False)[0]
            detections = parse_detections(result, model.names, args.conf, args.target_color)
            for d in detections:
                print(f"{d.label}: {d.confidence:.2f} @ ({d.center_x}, {d.center_y})")

            # Annotate only the detections we actually returned (including color filter)
            annotated = frame.copy()
            for d in detections:
                x1, y1, x2, y2 = d.bbox
                cv2.rectangle(annotated, (x1, y1), (x2, y2), (0, 255, 0), 2)
                cv2.putText(annotated, f"{d.label} {d.confidence:.2f}",
                            (x1, max(20, y1 - 8)), cv2.FONT_HERSHEY_SIMPLEX,
                            0.65, (0, 255, 0), 2)
            if args.source == "image":
                output = args.save or "detection_result.jpg"
                if not cv2.imwrite(str(Path(output)), annotated):
                    raise RuntimeError(f"Cannot save output to {output}")
                print(f"Saved {output}")
                break
            cv2.imshow("YOLO Cube Detection Test (press q)", annotated)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
    finally:
        camera.close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()


