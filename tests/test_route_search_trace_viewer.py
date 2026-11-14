import hashlib
import json
import re
import tempfile
import unittest
from pathlib import Path

from tools.route_search_trace_viewer import render


def header(input_id, include_cells, cell_count, digest, chunks, complete):
    return {
        "schema": "voidwright.land-route-search-input.v1", "recordType": "header",
        "inputId": input_id, "mapSnapshotId": "run:map:7:tick:30", "runId": "run",
        "purpose": "offline-fixture", "coordinateFrame": "planner local meters",
        "gridId": "7", "capturedTick": 30, "mapOrigin": {"x": 100, "y": 200, "z": 300},
        "mapAxisX": {"x": 1, "y": 0, "z": 0}, "mapAxisZ": {"x": 0, "y": 0, "z": 1},
        "supportPlaneOrigin": {"x": 100, "y": 200, "z": 300},
        "supportPlaneNormal": {"x": 0, "y": 1, "z": 0}, "supportPlaneResidualMeters": 0.01,
        "cellSizeMeters": 2, "minimumX": -10, "maximumX": 10, "minimumZ": -10, "maximumZ": 10,
        "vehicleHalfWidthMeters": 1.2, "vehicleHalfLengthMeters": 2.1,
        "minimumTurningRadiusMeters": 11.2, "startX": -6, "startZ": -6,
        "startHeadingRadians": 0, "goalX": 6, "goalZ": 6, "arrivalRadiusMeters": 3.1,
        "maximumExpandedStates": 1000, "primitiveLengthMeters": 1.8,
        "sourceBlockCount": 400, "abovePlaneBlockCount": 3, "atOrBelowPlaneBlockCount": 397,
        "obstacleCellCount": cell_count, "motionContractProvided": True,
        "forwardSupported": True, "ordinaryReverseSupported": False,
        "boundedRecoverySupported": False, "recoveryAtStartOnly": False,
        "maximumRecoveryMeters": 0, "maximumRouteMeters": None,
        "reverseStepPenaltyFactor": 0, "clearanceMarginMeters": 0.15,
        "routeTerrainEvidenceStatus": "UNKNOWN",
        "routeTerrainEvidenceReason": "planner input contains 2D obstacle cells only; route-bound terrain height and wheel-support samples are absent",
        "obstacleCellsSha256": digest, "capturedObstacleCellCount": cell_count if include_cells else 0,
        "obstacleCellsIncluded": include_cells, "cellSnapshotComplete": complete,
        "chunkCount": chunks,
    }


class RouteSearchTraceViewerTests(unittest.TestCase):
    def fixture_log(self, omit_snapshot_chunk=False, bad_hash=False):
        cells = [(-1, 1), (0, 1), (1, 1)]
        canonical = "".join(f"{x},{z}\n" for x, z in sorted(cells)).encode()
        digest = hashlib.sha256(canonical).hexdigest()
        if bad_hash:
            digest = "0" * 64
        lines = [
            "Voidwright evidence: type=land-route-search-input data=" + json.dumps(
                header("run:input:1", True, len(cells), digest, 1, True)),
            "Voidwright evidence: type=land-route-search-input data=" + json.dumps({
                "schema": "voidwright.land-route-search-input.v1", "recordType": "obstacleCells",
                "inputId": "run:input:1", "chunkIndex": 0, "chunkCount": 1,
                "cells": cells,
            }),
            "Voidwright evidence: type=land-route-search-input data=" + json.dumps(
                header("run:input:2", False, len(cells), digest, 0, False)),
            "Voidwright evidence: type=land-global-route run=run grid=7 vehicle=9 planId=run:plan:1 inputId=run:input:2 status=found reason=finite_radius_route_found_in_observed_map plannerModel=2d_occupancy_hypothesis physicalTraversability=UNKNOWN fullRouteSweptClearance=UNKNOWN fullRouteWheelSupport=UNKNOWN waypoints=2 pathMeters=12 rejectedCollisionPrimitives=5 rejectedOccupiedCellPrimitives=3 rejectedMapBoundaryPrimitives=2 firstReject=planner_occupied_cell firstRejectCell=0,1 firstRejectPose=0.1,-2,0.2",
            "Voidwright evidence: type=land-global-route-pose run=run grid=7 planId=run:plan:1 index=0 x=-6 z=-6 world=94,200,294 headingRad=0 gear=1 segmentM=0 cumulativeM=0",
            "Voidwright evidence: type=land-global-route-pose run=run grid=7 planId=run:plan:1 index=1 x=6 z=6 world=106,200,306 headingRad=0.5 gear=1 segmentM=12 cumulativeM=12",
        ]
        if omit_snapshot_chunk:
            lines.pop(1)
        temporary = tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", delete=False)
        temporary.write("\n".join(lines))
        temporary.close()
        self.addCleanup(Path(temporary.name).unlink, missing_ok=True)
        return Path(temporary.name)

    def test_renders_exact_planner_map_and_linked_route_without_claiming_clearance(self):
        page = render(self.fixture_log(), "run:input:2")
        self.assertIn("LAND planner-belief replay", page)
        self.assertIn("Planner-occupied cell (-1, 1)", page)
        self.assertIn("land-global-route: found", page)
        self.assertIn("model 2d_occupancy_hypothesis", page)
        self.assertIn("physical traversability UNKNOWN", page)
        self.assertIn("full-route swept clearance UNKNOWN", page)
        self.assertIn("wheel support UNKNOWN", page)
        self.assertIn("First planner rejection: planner_occupied_cell", page)
        self.assertIn("First planner-rejected occupied cell (0, 1)", page)
        self.assertIn("occupied cells 3 · map bounds 2 · total 5", page)
        self.assertIn("All reported route poses are present", page)
        self.assertIn("available corridor width UNKNOWN", page)
        self.assertIn("Terrain evidence supplied to planner", page)
        self.assertIn("route-bound terrain height and wheel-support samples are absent", page)
        self.assertIn("3D clearance UNKNOWN", page)
        self.assertIn("ground support UNKNOWN", page)
        self.assertIn("Required vehicle width: 2.400 m", page)
        self.assertIn("Pose world transform: MATCH · 2/2 captured poses matched", page)

    def test_unknown_evidence_names_missing_measurement_owner_and_acquisition(self):
        page = render(self.fixture_log(), "run:input:2")
        self.assertIn("UNKNOWN evidence and how to acquire it", page)
        self.assertIn("Physical traversability — UNKNOWN", page)
        self.assertIn("swept 3D clearance", page)
        self.assertIn("WorldDataTripwireProducer and VehicleAwareClearancePolicy", page)
        self.assertIn("plan-bound decision trace", page)
        self.assertIn("Full-route swept clearance and lateral margins — UNKNOWN", page)
        self.assertIn("available width and left/right margins", page)
        self.assertIn("Wheel support — UNKNOWN", page)
        self.assertIn("WorldDataTripwireProducer.VerifyGroundAndBody", page)
        self.assertIn("fresh per-wheel contact/support evidence", page)
        self.assertIn("requires separate authorization", page)
        self.assertIn("planned-route evaluation itself does not authorize movement", page)

    def test_missing_route_result_reports_its_producer_and_required_records(self):
        log = self.fixture_log()
        log.write_text("\n".join(
            line for line in log.read_text().splitlines()
            if "type=land-global-route " not in line and
               "type=land-global-route-pose " not in line))
        page = render(log, "run:input:2")
        self.assertIn("Planned route — UNKNOWN", page)
        self.assertIn("LAND planner route-result telemetry", page)
        self.assertIn("same-run result and its plan-bound waypoint records", page)

    def test_known_unsupported_terrain_is_not_relabelled_unknown(self):
        log = self.fixture_log()
        lines = []
        for line in log.read_text().splitlines():
            marker = "type=land-route-search-input data="
            if marker in line:
                prefix, payload = line.split(marker, 1)
                record = json.loads(payload)
                if record.get("recordType") == "header" and record.get("inputId") == "run:input:2":
                    record["routeTerrainEvidenceStatus"] = "UNSUPPORTED"
                    record["routeTerrainEvidenceReason"] = "fresh route-bound hazard measurement"
                line = prefix + marker + json.dumps(record)
            lines.append(line)
        log.write_text("\n".join(lines))
        page = render(log, "run:input:2")
        self.assertNotIn("Terrain along route — UNKNOWN", page)
        self.assertIn("UNSUPPORTED: fresh route-bound hazard measurement", page)

    def test_synthetic_route_fixture_shows_first_rejection_and_unknown_width(self):
        fixture = Path(__file__).parent / "fixtures/corridor-profiler/synthetic-planner-search.log"
        page = render(fixture, "synthetic:red:input:1")
        self.assertIn("First planner rejection: planner_occupied_cell", page)
        self.assertIn("First planner-rejected occupied cell (0, 0)", page)
        self.assertIn("available corridor width UNKNOWN", page)
        self.assertIn("finite_radius_route_found_in_observed_map", page)
        self.assertIn("Rejected motion primitives", page)
        self.assertIn("occupied cells 105 · map bounds 0 · total 105", page)
        self.assertIn("Pose world transform: UNKNOWN", page)
        self.assertIn("synthetic map contains 2D planner occupancy only", page)

    def test_reports_world_transform_mismatch_without_claiming_match(self):
        log = self.fixture_log()
        text = log.read_text(encoding="utf-8").replace(
            "world=94,200,294", "world=94.01,200,294",
        )
        log.write_text(text, encoding="utf-8")
        page = render(log, "run:input:2")
        self.assertIn("Pose world transform: MISMATCH · 1/2 captured poses matched", page)

    def test_reports_non_unit_map_axes_as_transform_mismatch(self):
        log = self.fixture_log()
        text = log.read_text(encoding="utf-8").replace(
            '"mapAxisX": {"x": 1, "y": 0, "z": 0}',
            '"mapAxisX": {"x": 2, "y": 0, "z": 0}',
        )
        log.write_text(text, encoding="utf-8")
        page = render(log, "run:input:2")
        self.assertIn("Pose world transform: MISMATCH", page)
        self.assertIn("map-axis basis MISMATCH", page)

    def test_marks_map_boundary_rejection_pose_without_inventing_occupied_cell(self):
        log = self.fixture_log()
        text = log.read_text(encoding="utf-8").replace(
            "firstReject=planner_occupied_cell firstRejectCell=0,1",
            "firstReject=planner_map_bounds firstRejectCell=none",
        ).replace("firstRejectPose=0.1,-2,0.2", "firstRejectPose=15,-15,0.2")
        log.write_text(text, encoding="utf-8")
        page = render(log, "run:input:2")
        self.assertIn("class=\"rejected-pose\"", page)
        self.assertIn("x,z,headingRad=15,-15,0.2", page)
        self.assertIn("location is a planner sample, not observed obstacle geometry", page)
        self.assertNotIn("First planner-rejected occupied cell (0, 1)", page)
        self.assertIn("First planner rejection: planner_map_bounds", page)
        dimensions = re.search(r'<svg width="([0-9.]+)" height="([0-9.]+)" viewBox="0 0 ([0-9.]+) ([0-9.]+)"', page)
        marker = re.search(r'<g class="rejected-pose">.*?<circle cx="([0-9.]+)" cy="([0-9.]+)"', page)
        self.assertIsNotNone(dimensions)
        self.assertIsNotNone(marker)
        self.assertTrue(0 <= float(marker.group(1)) <= float(dimensions.group(3)))
        self.assertTrue(0 <= float(marker.group(2)) <= float(dimensions.group(4)))

    def test_ignores_route_result_with_mismatched_run_identity(self):
        log = self.fixture_log()
        text = log.read_text(encoding="utf-8").replace(
            "type=land-global-route run=run grid=7",
            "type=land-global-route run=other-run grid=7",
        )
        log.write_text(text, encoding="utf-8")
        page = render(log, "run:input:2")
        self.assertIn("Route result ignored: its run or grid identity does not match the selected input.", page)
        self.assertNotIn("land-global-route: found", page)
        self.assertNotIn('class="footprint"', page)

    def test_ignores_route_result_with_mismatched_grid_identity(self):
        log = self.fixture_log()
        text = log.read_text(encoding="utf-8").replace(
            "type=land-global-route run=run grid=7",
            "type=land-global-route run=run grid=70",
        )
        log.write_text(text, encoding="utf-8")
        page = render(log, "run:input:2")
        self.assertIn("Route result ignored: its run or grid identity does not match the selected input.", page)
        self.assertNotIn("land-global-route: found", page)
        self.assertNotIn('class="footprint"', page)

    def test_does_not_borrow_waypoints_from_another_run_with_same_plan_id(self):
        log = self.fixture_log()
        lines = []
        for line in log.read_text(encoding="utf-8").splitlines():
            if "type=land-global-route-pose" in line:
                line = line.replace("run=run ", "run=other-run ")
            lines.append(line)
        log.write_text("\n".join(lines), encoding="utf-8")
        page = render(log, "run:input:2")
        self.assertIn("full-route distance profile is UNKNOWN", page)
        self.assertNotIn('class="footprint"', page)
        route = re.search(r'<path class="route" d="([^"]*)"', page).group(1)
        self.assertEqual(route, "")

    def test_does_not_borrow_waypoints_from_another_grid_with_same_plan_id(self):
        log = self.fixture_log()
        lines = []
        for line in log.read_text(encoding="utf-8").splitlines():
            if "type=land-global-route-pose" in line:
                line = line.replace("grid=7 ", "grid=70 ")
            lines.append(line)
        log.write_text("\n".join(lines), encoding="utf-8")
        page = render(log, "run:input:2")
        self.assertIn("full-route distance profile is UNKNOWN", page)
        self.assertNotIn('class="footprint"', page)
        route = re.search(r'<path class="route" d="([^"]*)"', page).group(1)
        self.assertEqual(route, "")

    def test_incomplete_pose_indices_are_not_connected_or_profiled_as_a_full_route(self):
        log = self.fixture_log()
        text = "\n".join(line for line in log.read_text(encoding="utf-8").splitlines()
                           if "type=land-global-route-pose" not in line or "index=1 " not in line)
        log.write_text(text, encoding="utf-8")
        page = render(log, "run:input:2")
        route = re.search(r'<path class="route" d="([^"]*)"', page).group(1)
        self.assertTrue(route.startswith("M"))
        self.assertNotIn(" L", route)
        self.assertIn("full-route distance profile is UNKNOWN", page)
        self.assertIn("No route stations to profile", page)

    def test_duplicate_pose_indices_make_the_path_ambiguous(self):
        log = self.fixture_log()
        text = log.read_text(encoding="utf-8")
        duplicated = next(line for line in text.splitlines()
                          if "type=land-global-route-pose" in line and "index=1 " in line)
        log.write_text(text + "\n" + duplicated, encoding="utf-8")
        page = render(log, "run:input:2")
        route = re.search(r'<path class="route" d="([^"]*)"', page).group(1)
        self.assertTrue(route.startswith("M"))
        self.assertNotIn(" L", route)
        self.assertIn("incomplete or ambiguous", page)
        self.assertIn("full-route distance profile is UNKNOWN", page)

    def test_legacy_route_result_keeps_missing_rejection_breakdown_unknown(self):
        log = self.fixture_log()
        text = log.read_text(encoding="utf-8")
        text = text.replace(
            " rejectedCollisionPrimitives=5 rejectedOccupiedCellPrimitives=3 rejectedMapBoundaryPrimitives=2",
            " rejectedCollisionPrimitives=5",
        )
        log.write_text(text, encoding="utf-8")
        page = render(log, "run:input:2")
        self.assertIn("occupied cells UNKNOWN · map bounds UNKNOWN · total 5", page)

    def test_legacy_trace_defaults_missing_route_terrain_evidence_to_unknown(self):
        log = self.fixture_log()
        lines = []
        for line in log.read_text(encoding="utf-8").splitlines():
            marker = "type=land-route-search-input data="
            route_marker = "type=land-global-route "
            if marker in line:
                record = json.loads(line.split(marker, 1)[1])
                record.pop("routeTerrainEvidenceStatus", None)
                record.pop("routeTerrainEvidenceReason", None)
                line = line.split(marker, 1)[0] + marker + json.dumps(record)
            elif route_marker in line:
                for field in ("plannerModel=2d_occupancy_hypothesis", "physicalTraversability=UNKNOWN",
                              "fullRouteSweptClearance=UNKNOWN", "fullRouteWheelSupport=UNKNOWN"):
                    line = line.replace(" " + field, "")
            lines.append(line)
        log.write_text("\n".join(lines), encoding="utf-8")
        page = render(log, "run:input:2")
        self.assertIn("Terrain evidence supplied to planner", page)
        self.assertIn("UNKNOWN: older route-input record does not include terrain-evidence provenance", page)
        self.assertIn("physical traversability UNKNOWN", page)
        self.assertIn("full-route swept clearance UNKNOWN", page)
        self.assertIn("wheel support UNKNOWN", page)

    def test_marks_missing_or_hash_mismatched_occupancy_snapshot_incomplete(self):
        page = render(self.fixture_log(omit_snapshot_chunk=True), "run:input:2")
        self.assertIn("Partial or hash-mismatched planner occupancy snapshot", page)
        page = render(self.fixture_log(bad_hash=True), "run:input:2")
        self.assertIn("Partial or hash-mismatched planner occupancy snapshot", page)

    def test_does_not_borrow_occupancy_snapshot_from_another_run(self):
        log = self.fixture_log()
        cells = [(-1, 1), (0, 1), (1, 1)]
        canonical = "".join(f"{x},{z}\n" for x, z in sorted(cells)).encode()
        foreign_header = header("other:input:1", True, len(cells),
                                hashlib.sha256(canonical).hexdigest(), 1, True)
        foreign_header["runId"] = "other-run"
        lines = [line for line in log.read_text(encoding="utf-8").splitlines()
                 if "run:input:1" not in line]
        lines.extend([
            "Voidwright evidence: type=land-route-search-input data=" + json.dumps(foreign_header),
            "Voidwright evidence: type=land-route-search-input data=" + json.dumps({
                "schema": "voidwright.land-route-search-input.v1", "recordType": "obstacleCells",
                "inputId": "other:input:1", "chunkIndex": 0, "chunkCount": 1,
                "cells": cells,
            }),
        ])
        log.write_text("\n".join(lines), encoding="utf-8")
        page = render(log, "run:input:2")
        self.assertIn("No obstacle-cell snapshot was captured for this map.", page)
        self.assertNotIn("Complete cell snapshot; its hash matches", page)

    def test_does_not_borrow_occupancy_snapshot_from_another_grid(self):
        log = self.fixture_log()
        cells = [(-1, 1), (0, 1), (1, 1)]
        canonical = "".join(f"{x},{z}\n" for x, z in sorted(cells)).encode()
        foreign_header = header("run:other-grid-input", True, len(cells),
                                hashlib.sha256(canonical).hexdigest(), 1, True)
        foreign_header["gridId"] = "70"
        lines = [line for line in log.read_text(encoding="utf-8").splitlines()
                 if "run:input:1" not in line]
        lines.extend([
            "Voidwright evidence: type=land-route-search-input data=" + json.dumps(foreign_header),
            "Voidwright evidence: type=land-route-search-input data=" + json.dumps({
                "schema": "voidwright.land-route-search-input.v1", "recordType": "obstacleCells",
                "inputId": "run:other-grid-input", "chunkIndex": 0, "chunkCount": 1,
                "cells": cells,
            }),
        ])
        log.write_text("\n".join(lines), encoding="utf-8")
        page = render(log, "run:input:2")
        self.assertIn("No obstacle-cell snapshot was captured for this map.", page)
        self.assertNotIn("Complete cell snapshot; its hash matches", page)

    def test_rejects_unknown_search_input(self):
        with self.assertRaisesRegex(ValueError, "inputId not found"):
            render(self.fixture_log(), "missing")


if __name__ == "__main__":
    unittest.main()
