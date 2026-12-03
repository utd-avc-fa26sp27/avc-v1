import pyzed.sl as sl
import numpy as np

class ZEDYOLODetector:
    """
    Wrapper for ZED X Camera running native ONNX YOLO model via TensorRT.
    """
    def __init__(self, onnx_path: str, confidence_thresh: float = 40.0, class_names=None):
        # class_names maps the model's class index (raw_label) to a name, e.g. ["black", "blue", "red", "yellow"].
        # It must match the class order in the training data.yaml. If None, labels are the class index as a string.
        self.class_names = list(class_names) if class_names else None

        self.zed = sl.Camera()
        init_params = sl.InitParameters()
        # ZED X supports HD1200, HD1080 and SVGA (not HD720). SVGA (960x600) is fastest on the Orin Nano.
        init_params.camera_resolution = sl.RESOLUTION.SVGA
        # The ZED object detection module requires depth. NEURAL_LIGHT is the fastest neural depth mode;
        # fall back to PERFORMANCE on older SDKs that don't have it.
        init_params.depth_mode = getattr(sl.DEPTH_MODE, "NEURAL_LIGHT", None) or sl.DEPTH_MODE.PERFORMANCE
        init_params.coordinate_system = sl.COORDINATE_SYSTEM.RIGHT_HANDED_Y_UP
        
        status = self.zed.open(init_params)
        if status != sl.ERROR_CODE.SUCCESS:
            raise RuntimeError(f"Cannot open ZED camera: {status}")

        obj_param = sl.ObjectDetectionParameters()
        obj_param.detection_model = sl.OBJECT_DETECTION_MODEL.CUSTOM_YOLOLIKE_BOX_OBJECTS
        obj_param.custom_onnx_file = onnx_path
        # Object tracking requires positional tracking to be enabled first; we only need per-frame boxes.
        obj_param.enable_tracking = False
        obj_param.enable_segmentation = False

        err = self.zed.enable_object_detection(obj_param)
        if err != sl.ERROR_CODE.SUCCESS:
            self.zed.close()
            raise RuntimeError(f"Failed to enable object detection: {err}")

        self.runtime_param = sl.ObjectDetectionRuntimeParameters()
        self.runtime_param.detection_confidence_threshold = confidence_thresh
        
        self.zed_image = sl.Mat()
        self.objects = sl.Objects()
        res = self.zed.get_camera_information().camera_configuration.resolution
        self.width, self.height = res.width, res.height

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
                class_id = int(obj.raw_label)
                if self.class_names and 0 <= class_id < len(self.class_names):
                    label = self.class_names[class_id].lower()
                else:
                    label = str(class_id)
                conf = float(obj.confidence)

                if target_color and target_color != "any" and label != target_color:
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