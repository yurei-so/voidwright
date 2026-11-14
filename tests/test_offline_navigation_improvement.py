import json
import subprocess
import tempfile
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
FIXTURE = ROOT / "tests/fixtures/corridor-profiler/synthetic-narrow-gate-route.json"
PROJECT = ROOT / "tools/RoutePlannerOffline/RoutePlannerOffline.csproj"


class OfflineNavigationImprovementTests(unittest.TestCase):
    def test_clearance_margin_requests_a_wider_bounded_route(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "comparison.json"
            subprocess.run([
                "dotnet", "run", "--project", str(PROJECT), "--",
                str(FIXTURE), str(output),
            ], cwd=ROOT, check=True, capture_output=True, text=True)
            result = json.loads(output.read_text())

        variants = {item["variant"]: item for item in result["variants"]}
        baseline = variants["recorded_planner_policy"]
        margin_aware = variants["margin_aware_route_hypothesis"]
        for variant in variants.values():
            self.assertEqual(variant["rejectedCollisionPrimitives"],
                             variant["rejectedOccupiedCellPrimitives"] +
                             variant["rejectedMapBoundaryPrimitives"])
        self.assertTrue(baseline["found"] and margin_aware["found"])
        self.assertAlmostEqual(baseline["pathMeters"], 9.0)
        self.assertGreater(margin_aware["pathMeters"], baseline["pathMeters"] + 3.0)
        self.assertLessEqual(margin_aware["pathMeters"], 40.0)
        self.assertGreater(len(margin_aware["route"]), 2)
        self.assertEqual(margin_aware["clearance"], "UNKNOWN")
        self.assertEqual(margin_aware["groundSupport"], "UNKNOWN")
        self.assertEqual(margin_aware["executionStatus"], "AUTHORIZATION_AND_3D_VALIDATION_REQUIRED")


if __name__ == "__main__":
    unittest.main()
