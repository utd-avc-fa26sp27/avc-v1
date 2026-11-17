#!/usr/bin/env python3
import argparse
import cv2
import numpy as np
from controller import VisualServoController
from detection import ZEDYOLODetector

CUBE_COLORS = frozenset({"red", "blue", "yellow", "black"})
# Class order of the trained cube model -- MUST match the order in its data.yaml (names: [...]).
# From the CVAT dataset data.yaml: 0 die-black, 1 die-yellow, 2 die-blue, 3 die-red.
CUBE_CLASS_NAMES = ["black", "yellow", "blue", "red"]

def main():
    parser = argparse.ArgumentParser(description="ZED Native YOLO Visual Servoing")
    parser.add_argument("--onnx", default="best.onnx", help="Path to YOLO ONNX file")
    parser.add_argument("--conf", type=float, default=40.0, help="Confidence threshold")
    parser.add_argument("--target-color", choices=sorted(CUBE_COLORS) + ["any"], default="yellow",
                        help="Target color, or 'any' to track the most confident detection of any class")
    parser.add_argument("--raw-labels", action="store_true",
                        help="Show class indices instead of cube color names (use with non-cube models like yolo11n)")
    parser.add_argument("--headless", action="store_true",
                        help="Run without the video window (e.g. over SSH with no display); stop with Ctrl+C")
    args = parser.parse_args()

    detector = ZEDYOLODetector(onnx_path=args.onnx, confidence_thresh=args.conf,
                               class_names=None if args.raw_labels else CUBE_CLASS_NAMES)
    controller = VisualServoController(kp=0.002, max_speed=0.4)

    img_w, img_h = detector.width, detector.height
    img_cx, img_cy = img_w // 2, img_h // 2
    print("[INFO] Starting execution loop... Press 'q' to exit.")

    try:
        while True:
            frame, detections = detector.grab_frame_and_detections(target_color=args.target_color)
            if frame is None:
                continue

            annotated = frame.copy()
            cv2.line(annotated, (img_cx, 0), (img_cx, img_h), (255, 0, 0), 1)
            cv2.line(annotated, (0, img_cy), (img_w, img_cy), (255, 0, 0), 1)

            target = max(detections, key=lambda d: d['confidence']) if detections else None

            if target:
                vx, vy = controller.compute_velocity(target['offset_x'], target['offset_y'])
                print(f"[LOCKED] {target['label'].upper()} ({target['confidence']:.1f}%) | Cmds: Vx={vx:.2f}, Vy={vy:.2f}")

                pts = np.array(target['box_2d'], np.int32).reshape((-1, 1, 2))
                cv2.polylines(annotated, [pts], True, (0, 255, 0), 3)
                cv2.line(annotated, (img_cx, img_cy), (target['center_x'], target['center_y']), (0, 0, 255), 2)
            else:
                print("[SEARCHING] Scanning for target die...")

            if not args.headless:
                cv2.imshow("ZED Visual Servoing", annotated)
                if cv2.waitKey(1) & 0xFF == ord('q'):
                    break
    except KeyboardInterrupt:
        pass
    finally:
        detector.close()
        if not args.headless:
            cv2.destroyAllWindows()

if __name__ == "__main__":
    main()