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
        self.assertIn("Available left", page)
        self.assertIn("UNKNOWN", page)

    def test_evaluator_generated_blocked_fixture_preserves_visual_decision(self):
        fixture = Path(__file__).parent / "fixtures/corridor-profiler/blocked.json"
        trace = json.loads(fixture.read_text())
        page = clearance_trace_viewer.render(trace)
        self.assertEqual(trace["status"], "BLOCKED")
        self.assertEqual(trace["segments"][0]["status"], "BLOCKED")
        self.assertEqual(trace["segments"][0]["obstacleIdentity"], trace["obstacleIdentity"])
        self.assertEqual(trace["segments"][0]["stationStartMeters"], 0)
        self.assertGreater(trace["segments"][0]["stationEndMeters"], 0)
        self.assertIn("Evaluator swept bound · segment 0", page)
        self.assertIn(trace["obstacleIdentity"] + " · evaluator conflict", page)

    def test_evaluator_fixture_matrix_classifications(self):
        root = Path(__file__).parent / "fixtures/corridor-profiler"
        expected = {"traversable.json":"TRAVERSABLE", "narrow-valid.json":"TRAVERSABLE",
                    "blocked.json":"BLOCKED", "stale-geometry.json":"UNKNOWN",
                    "unknown-support.json":"UNKNOWN"}
        for name, status in expected.items():
            with self.subTest(fixture=name):
                trace = json.loads((root/name).read_text())
                self.assertEqual(trace["status"], status)
                page = clearance_trace_viewer.render(trace)
                self.assertIn("Evaluator decision: " + status, page)
        narrow = json.loads((root/"narrow-valid.json").read_text())
        self.assertEqual(narrow["status"], "TRAVERSABLE")
        self.assertEqual(narrow["segments"][0]["profileClass"], "NARROW")
        unsupported = json.loads((root/"unknown-support.json").read_text())
        self.assertFalse(unsupported["supportVerified"])
        self.assertEqual(unsupported["supportEvidenceSource"], "synthetic-per-wheel-support")

    def test_rejects_wrong_schema(self):
        with self.assertRaises(ValueError):
            clearance_trace_viewer.render({"schema":"wrong"})

    def test_uses_gravity_aligned_projection(self):
        trace = json.loads((Path(__file__).parent / "fixtures/corridor-profiler/blocked.json").read_text())
        trace["gravityUp"] = {"x":1,"y":0,"z":0}
        trace["gravityUpKnown"] = True
        page = clearance_trace_viewer.render(trace)
        self.assertIn("Evaluator swept bound · segment 0", page)


if __name__ == "__main__":
    unittest.main()
