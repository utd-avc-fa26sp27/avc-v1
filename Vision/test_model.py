import cv2
import numpy as np
import pyzed.sl as sl
from ultralytics import YOLO

# Camera position relative to the drone's center, in meters.
CAM_OFFSET_X = 0.0   # right
CAM_OFFSET_Y = 0.0   # forward

model = YOLO("runs/dice/weights/best.pt")

zed = sl.Camera()
init = sl.InitParameters()
init.camera_resolution = sl.RESOLUTION.HD1080
init.camera_fps = 30
init.depth_mode = sl.DEPTH_MODE.PERFORMANCE
init.coordinate_units = sl.UNIT.METER
init.coordinate_system = sl.COORDINATE_SYSTEM.IMAGE   # camera frame: X right, Y down-in-image, Z out of the lens
if zed.open(init) != sl.ERROR_CODE.SUCCESS:
    raise SystemExit("Could not open the ZED camera")

img = sl.Mat()
cloud = sl.Mat()

while True:
    if zed.grab() != sl.ERROR_CODE.SUCCESS:
        continue
    zed.retrieve_image(img, sl.VIEW.LEFT)
    zed.retrieve_measure(cloud, sl.MEASURE.XYZ)
    frame = cv2.cvtColor(img.get_data(), cv2.COLOR_BGRA2BGR)
    xyz = cloud.get_data()[:, :, :3]
    h, w = frame.shape[:2]

    r = model.predict(frame, imgsz=960, half=True, conf=0.8, verbose=False)[0]
    out = r.plot()
    cv2.drawMarker(out, (w // 2, h // 2), (0, 0, 255), cv2.MARKER_CROSS, 40, 2)  # point directly below the camera

    for b in r.boxes:
        x1, y1, x2, y2 = [int(v) for v in b.xyxy[0]]
        cx, cy = (x1 + x2) // 2, (y1 + y2) // 2
        hw, hh = max((x2 - x1) // 6, 1), max((y2 - y1) // 6, 1)
        patch = xyz[max(cy - hh, 0):min(cy + hh + 1, h), max(cx - hw, 0):min(cx + hw + 1, w)].reshape(-1, 3)
        patch = patch[np.isfinite(patch).all(axis=1)]
        if len(patch) == 0:
            continue
        Xc, Yc, Zc = np.median(patch, axis=0)

        # Camera frame -> drone frame (camera pointing straight down, image top toward the nose)
        X = Xc + CAM_OFFSET_X     # right
        Y = -Yc + CAM_OFFSET_Y    # forward
        Z = Zc                    # down (distance below the camera to the die's top)

        name, conf = model.names[int(b.cls)], float(b.conf)
        print(f"{name} {conf:.2f}  X={X:+.2f} Y={Y:+.2f} Z={Z:.2f} m")
        cv2.putText(out, f"X{X:+.2f} Y{Y:+.2f} Z{Z:.2f}m", (x1, min(y2 + 25, h - 5)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)

    cv2.imshow("dice", out)
    if cv2.waitKey(1) == ord("q"):
        break

zed.close()
cv2.destroyAllWindows()
