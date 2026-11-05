# Pure parsing tests (no camera, torch, or YOLO installation required)

from types import SimpleNamespace
from vision.cube_detection import parse_detections


def fake_box(cls, conf, xyxy):
    return SimpleNamespace(cls=[cls], conf=[conf], xyxy=[xyxy])


def test_extracts_label_box_and_pixel_center():
    result = SimpleNamespace(boxes=[fake_box(0, 0.9, [10, 20, 50, 60])])
    items = parse_detections(result, {0: "red"})
    assert len(items) == 1
    assert (items[0].label, items[0].center_x, items[0].center_y) == ("red", 30, 40)
    assert items[0].bbox == (10, 20, 50, 60)


def test_filters_by_confidence_and_requested_color():
    result = SimpleNamespace(boxes=[fake_box(0, 0.2, [0, 0, 10, 10]),
                                    fake_box(1, 0.8, [0, 0, 20, 20])])
    assert len(parse_detections(result, {0: "red", 1: "blue"}, 0.35, "blue")) == 1
    assert parse_detections(result, {0: "red", 1: "blue"}, 0.35, "red") == []
