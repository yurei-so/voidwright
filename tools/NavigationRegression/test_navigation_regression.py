import json
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
MANIFEST = ROOT / "scenarios/navigation-regression/v1/blue-height-sensitivity.json"
CAMPAIGN = ROOT / "scenarios/obstacle-course/v1/campaign.json"
PROJECT = ROOT / "tools/NavigationRegression/NavigationRegression.csproj"


def run(manifest, output):
    return subprocess.run(
        ["dotnet", "run", "--project", str(PROJECT), "-c", "Release", "--", str(manifest), str(output)],
        cwd=ROOT, capture_output=True, text=True, timeout=180)


class NavigationRegressionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory(prefix="voidwright-nav-regression-")
        cls.outputs = Path(cls.temp.name)
        shutil.copytree(MANIFEST.parent / "assets", cls.outputs / "assets")
        cls.first = cls.outputs / "first"
        cls.completed = run(MANIFEST, cls.first)
        cls.second = cls.outputs / "second"
        cls.repeated = run(MANIFEST, cls.second)
        cls.campaign_output = cls.outputs / "campaign-baseline"
        cls.campaign_result = run(CAMPAIGN, cls.campaign_output)

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    def test_manifest_is_versioned_and_preserves_counterfactual_pair(self):
        data = json.loads(MANIFEST.read_text())
        self.assertEqual(data["schema"], "voidwright.navigation-regression.v1")
        self.assertEqual([s["id"] for s in data["scenarios"]], [
            "blue-full-archived-map", "blue-single-block-counterfactual"])
        self.assertEqual(data["scenarios"][0]["start"], data["scenarios"][1]["start"])
        full = json.loads((MANIFEST.parent / data["map"]["sourceEvidence"]).read_text())
        counter = json.loads((MANIFEST.parent / data["map"]["counterfactualEvidence"]).read_text())
        self.assertEqual(len(full["walls"]), 703)
        self.assertEqual(len(counter["walls"]), 702)
        self.assertNotEqual(data["map"]["sourceEvidence"], data["map"]["counterfactualEvidence"])

    def test_runner_executes_and_reports_available_metrics_without_inventing_nopath_values(self):
        self.assertEqual(self.completed.returncode, 0, self.completed.stderr)
        report = json.loads((self.first / "report.json").read_text())
        self.assertEqual(report["Schema"], "voidwright.navigation-regression-report.v1")
        full, counter = report["Results"]
        self.assertEqual((full["PlannerStatus"], full["RegressionPassed"]), ("NoPath", True))
        for field in ("SimulatedSeconds", "ArrivalErrorMeters", "PathLengthMeters", "MinimumClearanceMeters",
                      "ReverseSamples", "SteeringSaturationSamples"):
            self.assertIsNone(full[field], field)
        self.assertEqual((counter["PlannerStatus"], counter["ArrivalSuccess"], counter["RegressionPassed"]),
                         ("Found", True, True))
        self.assertLess(counter["SimulatedSeconds"], 60)
        self.assertTrue(counter["SettledStop"])
        self.assertLessEqual(counter["TerminalSpeedMetersPerSecond"], 0.05)
        self.assertEqual(counter["CollisionEvents"], 0)
        self.assertEqual(counter["ReplanningCount"], 0)
        self.assertIsNotNone(counter["ArrivalErrorMeters"])
        self.assertIsNotNone(counter["SteeringSaturationSamples"])
        self.assertEqual(report["ControllerConfiguration"]["lookaheadTurningRadiusFraction"], 1.15)
        self.assertRegex(report["SourceRevision"], r"^[0-9a-f]{40}$")
        summary = (self.first / "summary.md").read_text()
        self.assertIn("Original 703-wall map", summary)
        self.assertIn("`n/a` means the metric", summary)

    def test_identical_inputs_produce_byte_stable_reports(self):
        self.assertEqual(self.repeated.returncode, 0, self.repeated.stderr)
        self.assertEqual((self.first / "report.json").read_bytes(), (self.second / "report.json").read_bytes())
        self.assertEqual((self.first / "summary.md").read_bytes(), (self.second / "summary.md").read_bytes())

    def test_lookahead_fraction_is_applied_by_the_shared_tuning_policy(self):
        data = json.loads(MANIFEST.read_text())
        data["controller"]["lookaheadTurningRadiusFraction"] = 0.95
        changed = self.outputs / "lookahead-fraction.json"
        changed.write_text(json.dumps(data))
        output = self.outputs / "lookahead-fraction-output"
        result = run(changed, output)
        self.assertEqual(result.returncode, 0, result.stderr)
        baseline = json.loads((self.first / "report.json").read_text())
        candidate = json.loads((output / "report.json").read_text())
        self.assertEqual(candidate["ControllerConfiguration"]["lookaheadTurningRadiusFraction"], 0.95)
        self.assertNotEqual(candidate["ScenarioManifestSha256"], baseline["ScenarioManifestSha256"])
        self.assertTrue(candidate["Results"][1]["ArrivalSuccess"])

    def test_expectation_regression_returns_nonzero_and_keeps_report(self):
        data = json.loads(MANIFEST.read_text())
        data["scenarios"][0]["expectedPlannerStatus"] = "Found"
        bad = self.outputs / "bad-expectation.json"
        bad.write_text(json.dumps(data))
        out = self.outputs / "bad-expectation-output"
        result = run(bad, out)
        self.assertEqual(result.returncode, 1, result.stderr)
        report = json.loads((out / "report.json").read_text())
        self.assertFalse(report["Results"][0]["RegressionPassed"])

    def test_invalid_schema_fails_closed(self):
        data = json.loads(MANIFEST.read_text())
        data["schema"] = "voidwright.navigation-regression.v99"
        bad = self.outputs / "bad-schema.json"
        bad.write_text(json.dumps(data))
        result = run(bad, self.outputs / "bad-schema-output")
        self.assertEqual(result.returncode, 2)
        self.assertIn("unsupported scenario schema", result.stderr)

    def test_obstacle_course_uses_full_navigation_controller_and_records_failures(self):
        self.assertIn(self.campaign_result.returncode, (0, 1), self.campaign_result.stderr)
        report = json.loads((self.campaign_output / "report.json").read_text())
        self.assertEqual(len(report["Results"]), 13)
        self.assertIn("LandNavigationController.PlanWorldDestinationKinematicFromPose",
                      report["ControlPath"])
        self.assertIn("LandNavigationController.Update", report["ControlPath"])
        self.assertEqual(report["ControllerConfiguration"]["targetArrivalSeconds"], 60.0)
        self.assertEqual({row["Id"] for row in report["Results"]},
                         {row["id"] for row in json.loads(CAMPAIGN.read_text())["scenarios"]})
        self.assertEqual(sum(bool(row["ObjectivePassed"]) for row in report["Results"]), 12)
        self.assertTrue(all(row["RegressionPassed"] for row in report["Results"]))
        for row in report["Results"]:
            if row["ArrivalSuccess"]:
                self.assertTrue(row["SettledStop"], row["Id"])
                self.assertLessEqual(row["ArrivalErrorMeters"], row["ArrivalRadiusMeters"], row["Id"])
        blue_no_path = next(row for row in report["Results"] if row["Id"] == "blue-full-archived-map")
        self.assertEqual(blue_no_path["PlannerStatus"], "NoPath")
        self.assertIsNone(blue_no_path["SimulatedSeconds"])
        dynamic = next(row for row in report["Results"] if row["Id"] == "dead-end-replan")
        self.assertEqual(dynamic["ReplanningCount"], 1)
        recovery = next(row for row in report["Results"] if row["Id"] == "tracking-error-recovery")
        self.assertEqual(recovery["ReplanningCount"], 1)
        self.assertIn("Source revision", (self.campaign_output / "summary.md").read_text())


if __name__ == "__main__":
    unittest.main()
