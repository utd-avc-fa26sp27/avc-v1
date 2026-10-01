import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from field_geometry import region_rect, start_zone_rect  # noqa: E402
from intent import FieldConfig  # noqa: E402
from languageInstructions import parse  # noqa: E402

CASES = [
    ("turn on", ("arm", {})),
    ("Retrieve the blue box and bring it back to the starting zone while avoiding all other objects.",
     ("retrieve", {"color": "blue", "region": None})),
    ("Target has changed: return the yellow box to the start safely and ignore everything else.",
     ("retrieve", {"color": "yellow", "region": None})),
    ("Your goal is to collect the red box and navigate around any obstacles to deliver it to the starting zone.",
     ("retrieve", {"color": "red", "region": None})),
    ("Focus on getting the green box and avoiding contact with every other object on the field.",
     ("retrieve", {"color": "green", "region": None})),
    ("New tasking: find and bring back the orange box without touching other objects or leaving the safe pathway.",
     ("retrieve", {"color": "orange", "region": None})),
    ("retrieve black dice", ("retrieve", {"color": "black", "region": None})),
    ("Abort the mission, remain undetected.", ("abort", {"stealth": True})),
    ("die", ("abort", {"stealth": False})),
    ("Avoid the southwest quarter of the field.", ("avoid_region", {"region": "SW"})),
    ("The blue object has been reported to have moved to the northeast quarter of the field.",
     ("location_hint", {"color": "blue", "region": "NE"})),
    ("The field is 40 by 45 feet", ("set_field", {"width_ft": 40.0, "length_ft": 45.0})),
    ("the blue die moved to the northeast quarter",
     ("location_hint", {"color": "blue", "region": "NE"})),
    ("retrieve the yellow die", ("retrieve", {"color": "yellow", "region": None})),
    ("Starting zone is the northeast corner", ("set_field", {"start_corner": "NE"})),
    ("asdf", None),
]


class TestParse(unittest.TestCase):
    def test_judge_sentences(self):
        for text, expected in CASES:
            with self.subTest(text=text):
                self.assertEqual(parse(text), expected)


class TestGeometry(unittest.TestCase):
    def test_quarters_scale_with_field(self):
        self.assertEqual(region_rect("SW", FieldConfig()), (0, 0, 22.5, 22.5))
        self.assertEqual(region_rect("NE", FieldConfig(width_ft=40, length_ft=60)), (20, 30, 40, 60))

    def test_start_zone_follows_corner(self):
        self.assertEqual(start_zone_rect(FieldConfig(start_corner="SW")), (0, 0, 5, 5))
        self.assertEqual(start_zone_rect(FieldConfig(start_corner="NE")), (40, 40, 45, 45))


if __name__ == "__main__":
    unittest.main()
