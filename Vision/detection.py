import sys
import pyzed.sl as sl
import numpy as np

class ZEDYOLODetector:
    """
    Wrapper for ZED X Camera running native ONNX YOLO model via TensorRT.
    """
    def __init__(self, onnx_path: str, confidence_thresh: float = 40.0):
        self.zed = sl.Camera()
        init_params = sl.InitParameters()
        init_params.camera_resolution = sl.RESOLUTION.HD720
        init_params.depth_mode = sl.DEPTH_MODE.NONE  # Disabled for max Orin Nano 2D performance
        init_params.coordinate_system = sl.COORDINATE_SYSTEM.RIGHT_HANDED_Y_UP
        
        status = self.zed.open(init_params)
        if status != sl.ERROR_CODE.SUCCESS:
            raise RuntimeError(f"Cannot open ZED camera: {status}")

        obj_param = sl.ObjectDetectionParameters()
        obj_param.detection_model = sl.OBJECT_DETECTION_MODEL.CUSTOM_YOLOLIKE_BOX_OBJECTS
        obj_param.custom_onnx_file = onnx_path
        obj_param.enable_tracking = True
        obj_param.enable_segmentation = False

        err = self.zed.enable_object_detection(obj_param)
        if err != sl.ERROR_CODE.SUCCESS:
            self.zed.close()
            raise RuntimeError(f"Failed to enable object detection: {err}")

        self.runtime_param = sl.ObjectDetectionRuntimeParameters()
        self.runtime_param.detection_confidence_threshold = confidence_thresh
        
        self.zed_image = sl.Mat()
        self.objects = sl.Objects()
        self.width, self.height = 1280, 720

    def grab_frame_and_detections(self, target_color: str = None):
        """Grabs a frame and retrieves parsed object detections matching target color."""
        if self.zed.grab() != sl.ERROR_CODE.SUCCESS:
            return None, []

        self.zed.retrieve_image(self.zed_image, sl.VIEW.LEFT)
        frame = self.zed_image.get_data()

        self.zed.retrieve_objects(self.objects, self.runtime_param)
        valid_detections = []

        if self.objects.is_new:
            img_cx, img_cy = self.width // 2, self.height // 2
            for obj in self.objects.object_list:
                label = str(obj.raw_label).lower().strip()
                conf = float(obj.confidence)

                if target_color and label != target_color:
                    continue

                box_2d = obj.bounding_box_2d
                xs = [pt[0] for pt in box_2d]
                ys = [pt[1] for pt in box_2d]
                cx = int(sum(xs) / len(xs))
                cy = int(sum(ys) / len(ys))

                valid_detections.append({
                    "label": label,
                    "confidence": conf,
                    "box_2d": box_2d,
                    "center_x": cx,
                    "center_y": cy,
                    "offset_x": cx - img_cx,
                    "offset_y": cy - img_cy
                })

        return frame, valid_detections

    def close(self):
        self.zed.disable_object_detection()
        self.zed.close()