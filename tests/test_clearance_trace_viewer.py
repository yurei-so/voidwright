import json
import tempfile
import unittest
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import clearance_trace_viewer


class ClearanceTraceViewerTests(unittest.TestCase):
    def test_highlights_only_evaluator_named_obstacle_and_keeps_width_unknown(self):
        trace = {
            "schema": "voidwright.clearance-decision-trace.v1", "status": "BLOCKED",
            "reasonCode": "swept_envelope_intersects_obstacle", "obstacleIdentity": "wall-A",
            "candidatePath": [{"x": 0, "y": 0, "z": 0}, {"x": 4, "y": 0, "z": 0}],
            "observedObstacles": [
                {"identity": "wall-A", "bounds": {"min": {"x": 2,"y":-1,"z":-1}, "max": {"x":3,"y":1,"z":1}}},
                {"identity": "wall-B", "bounds": {"min": {"x": 6,"y":-1,"z":-1}, "max": {"x":7,"y":1,"z":1}}}],
            "lateralWidthProfile": {"status":"UNKNOWN"}}
        page = clearance_trace_viewer.render(trace)
        self.assertIn("wall-A · evaluator conflict", page)
        self.assertIn("wall-B · observed geometry", page)
        self.assertIn("UNKNOWN · evaluator did not provide station-wise", page)

    def test_rejects_wrong_schema(self):
        with self.assertRaises(ValueError):
            clearance_trace_viewer.render({"schema":"wrong"})


if __name__ == "__main__":
    unittest.main()
