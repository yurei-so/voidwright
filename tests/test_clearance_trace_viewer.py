import json
import re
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

    def test_plots_only_recorded_width_lower_bounds_and_separates_execution(self):
        trace = {
            "schema": "voidwright.clearance-decision-trace.v1", "status": "TRAVERSABLE",
            "candidatePath": [{"x": 0, "y": 0, "z": 0}, {"x": 4, "y": 0, "z": 0}],
            "executedPath": [{"x": 0, "y": 0, "z": 0}, {"x": 2, "y": 0, "z": 1}],
            "lateralWidthProfile": {"status": "LOWER_BOUND", "reason": "bounded fixture"},
            "segments": [{"index": 0, "stationStartMeters": 0, "stationEndMeters": 4,
                "status": "TRAVERSABLE", "profileClass": "NARROW", "requiredHalfWidthMeters": 1,
                "availableWidthLowerBoundMeters": 2.6,
                "availableLeftMeters": 1.2, "availableRightMeters": 1.4,
                "leftMarginMeters": 0.2, "rightMarginMeters": 0.4}]}
        page = clearance_trace_viewer.render(trace)
        self.assertIn("available width lower bound", page)
        self.assertIn("LOWER_BOUND", page)
        self.assertIn('class="executed"', page)
        self.assertIn("orange dashed: executed", page)

    def test_long_routes_and_swept_bounds_fit_map_viewport(self):
        trace = {
            "schema": "voidwright.clearance-decision-trace.v1", "status": "UNKNOWN",
            "candidatePath": [{"x": 0, "y": 0, "z": 0}, {"x": 0, "y": 0, "z": 100}],
            "segments": [{"index": 0, "status": "UNKNOWN", "profileClass": "UNKNOWN",
                "stationStartMeters": 0, "stationEndMeters": 100,
                "sweptBounds": {"min": {"x": -500, "y": -1, "z": -10},
                                "max": {"x": 500, "y": 1, "z": 110}}}]}
        page = clearance_trace_viewer.render(trace)
        route = re.search(r'<path class="route" d="([^"]+)"', page).group(1)
        coordinates = [tuple(map(float, pair.split(","))) for pair in
                       re.findall(r"[-0-9.]+,[-0-9.]+", route)]
        self.assertTrue(coordinates)
        self.assertTrue(all(0 <= x <= 880 and 0 <= y <= 430 for x, y in coordinates))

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
        self.assertIn('id="decision-inspector"', page)
        self.assertIn('data-inspect-kind="station"', page)
        self.assertIn('data-inspect-kind="obstacle"', page)
        self.assertIn("trace.reasonCode", page)
        self.assertIn("trace.sourceArtifactHash", page)
        self.assertIn("observationAgeTicks:trace.observationAgeTicks", page)
        self.assertIn("trace.trajectoryMaximumDeviationMeters", page)
        self.assertIn("Planner occupancy belief is a separate evidence source", page)
        self.assertIn("Click a colored route segment", page)

    def test_evaluator_fixture_matrix_classifications(self):
        root = Path(__file__).parent / "fixtures/corridor-profiler"
        expected = {"traversable.json":"TRAVERSABLE", "narrow-valid.json":"TRAVERSABLE",
                    "near-side-wall.json":"TRAVERSABLE",
                    "blocked.json":"BLOCKED", "insufficient-width.json":"BLOCKED",
                    "stale-geometry.json":"UNKNOWN",
                    "unknown-support.json":"UNKNOWN"}
        for name, status in expected.items():
            with self.subTest(fixture=name):
                trace = json.loads((root/name).read_text())
                self.assertEqual(trace["status"], status)
                page = clearance_trace_viewer.render(trace)
                self.assertIn("Evaluator decision: " + status, page)
        unknown_support_page = clearance_trace_viewer.render(
            json.loads((root/"unknown-support.json").read_text()))
        self.assertIn('data-clearance-class="UNKNOWN"', unknown_support_page)
        traversable_page = clearance_trace_viewer.render(
            json.loads((root/"traversable.json").read_text()))
        self.assertIn('data-clearance-class="TRAVERSABLE"', traversable_page)
        narrow_page = clearance_trace_viewer.render(
            json.loads((root/"narrow-valid.json").read_text()))
        self.assertIn('data-clearance-class="NARROW"', narrow_page)
        blocked_page = clearance_trace_viewer.render(
            json.loads((root/"blocked.json").read_text()))
        self.assertIn('data-clearance-class="BLOCKED"', blocked_page)
        narrow = json.loads((root/"narrow-valid.json").read_text())
        self.assertEqual(narrow["status"], "TRAVERSABLE")
        self.assertEqual(narrow["segments"][0]["profileClass"], "NARROW")
        self.assertEqual(narrow["lateralWidthProfile"]["status"], "LOWER_BOUND")
        self.assertIn("not physical corridor-wall locations", narrow["lateralWidthProfile"]["reason"])
        self.assertIn("1.240 m", clearance_trace_viewer.render(narrow))
        near_side = json.loads((root/"near-side-wall.json").read_text())
        near_side_segment = near_side["segments"][0]
        self.assertEqual(near_side_segment["profileClass"], "NARROW")
        self.assertEqual(near_side_segment["clearanceBasis"],
                         "observed-free-volume and conservative projected obstacle bounds")
        self.assertAlmostEqual(near_side_segment["availableWidthLowerBoundMeters"],
                               near_side_segment["availableLeftMeters"] + near_side_segment["availableRightMeters"])
        self.assertAlmostEqual(min(near_side_segment["availableLeftMeters"],
                                   near_side_segment["availableRightMeters"]), 0.65)
        unsupported = json.loads((root/"unknown-support.json").read_text())
        self.assertFalse(unsupported["supportVerified"])
        self.assertEqual(unsupported["supportEvidenceSource"], "synthetic-per-wheel-support")

        insufficient = json.loads((root/"insufficient-width.json").read_text())
        segment = insufficient["segments"][0]
        self.assertEqual(segment["obstacleIdentity"], "intruding-side-wall")
        self.assertEqual(segment["stationStartMeters"], 0)
        self.assertGreater(segment["stationEndMeters"], 0)
        self.assertLess(segment["availableWidthLowerBoundMeters"],
                        segment["requiredHalfWidthMeters"] * 2)
        self.assertLess(min(segment["leftMarginMeters"], segment["rightMarginMeters"]), 0)
        page = clearance_trace_viewer.render(insufficient)
        self.assertIn("BLOCKED", page)
        self.assertIn("intruding-side-wall · evaluator conflict", page)
        self.assertIn("-0.200 m", page)
        omitted_obstacle = dict(insufficient, observedObstacles=[], observedObstacleRecordsOmitted=1)
        self.assertIn("evaluator conflict geometry retained on blocked station",
                      clearance_trace_viewer.render(omitted_obstacle))
        with tempfile.TemporaryDirectory() as directory:
            log = Path(directory) / "evaluator.log"
            log.write_text("Voidwright evidence: type=land-clearance-decision data=" +
                           json.dumps(insufficient) + "\n")
            replayed = clearance_trace_viewer.read_trace(log, insufficient["decisionId"])
            self.assertEqual(replayed["segments"][0]["obstacleIdentity"], "intruding-side-wall")
            self.assertIn("-0.200 m", clearance_trace_viewer.render(replayed))

    def test_rejects_wrong_schema(self):
        with self.assertRaises(ValueError):
            clearance_trace_viewer.render({"schema":"wrong"})

    def test_reads_latest_or_exact_evaluator_record_from_game_log(self):
        first = {"schema":"voidwright.clearance-decision-trace.v1", "decisionId":"run:1",
                 "status":"UNKNOWN", "candidatePath":[{"x":0,"y":0,"z":0}]}
        second = {"schema":"voidwright.clearance-decision-trace.v1", "decisionId":"run:2",
                  "status":"BLOCKED", "candidatePath":[{"x":0,"y":0,"z":0}]}
        with tempfile.TemporaryDirectory() as directory:
            log = Path(directory) / "game.log"
            log.write_text("noise before\nVoidwright evidence: type=land-clearance-decision data=" +
                           json.dumps(first) + "\nVoidwright evidence: type=land-clearance-decision data=" +
                           json.dumps(second) + "\nnoise after\n")
            self.assertEqual(clearance_trace_viewer.read_trace(log)["decisionId"], "run:2")
            self.assertEqual(clearance_trace_viewer.read_trace(log, "run:1")["status"], "UNKNOWN")
            with self.assertRaisesRegex(ValueError, "was not found"):
                clearance_trace_viewer.read_trace(log, "missing")

    def test_reports_game_log_without_evaluator_trace(self):
        with tempfile.TemporaryDirectory() as directory:
            log = Path(directory) / "game.log"
            log.write_text("Voidwright world-data Tripwire: status=UNKNOWN\n")
            with self.assertRaisesRegex(ValueError, "no type=land-clearance-decision"):
                clearance_trace_viewer.read_trace(log)

    def test_uses_gravity_aligned_projection(self):
        trace = json.loads((Path(__file__).parent / "fixtures/corridor-profiler/blocked.json").read_text())
        trace["gravityUp"] = {"x":1,"y":0,"z":0}
        trace["gravityUpKnown"] = True
        page = clearance_trace_viewer.render(trace)
        self.assertIn("Evaluator swept bound · segment 0", page)


if __name__ == "__main__":
    unittest.main()
