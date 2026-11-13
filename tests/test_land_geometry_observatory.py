import json
import tempfile
import unittest
from pathlib import Path

from PIL import Image

from tools.land_geometry_observatory import (
    EXPECTED_W_GRID_ID,
    collision_query_summary,
    load_observations,
    render_ground_view,
    render_view,
)


class LandGeometryObservatoryTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)
        self.tape_path = self.root / "tape.json"
        self.ground_path = self.root / "ground.json"
        self.host_path = self.root / "host.json"
        self.mod_path = self.root / "mod.json"
        self.agent_path = self.root / "agent.json"
        self.tape = {
            "schemaVersion": 2,
            "source": "LandGeometryTapeMeasure",
            "capturedAtUtc": "2026-10-28T18:31:20Z",
            "capturedSimulationTick": 5500,
            "coreEntityId": 159134837473620100,
            "rootGridEntityId": EXPECTED_W_GRID_ID,
            "referencePositionWorld": [10.0, 20.0, 30.0],
            "coordinateFrame": {"axesWorldRightUpForward": [[1, 0, 0], [0, 1, 0], [0, 0, 1]]},
            "wheelLayout": {"wheelbaseMeters": 3.0, "frontTrackWidthMeters": 2.6, "rearTrackWidthMeters": 2.6},
            "chassisEnvelope": {"status": "partial_sampled_collision_points_only", "sampledCollisionPointsWorld": [[10, 19, 30]]},
            "wheelSupportStatus": "not_collected_by_tape_measure",
            "wheelContactPatchStatus": "unknown_not_measured",
            "forwardPathStatus": "unknown_not_evaluated",
            "actuatorDispatch": "none",
            "measuredSamples": 0,
            "wheels": [{
                "suspensionEntityId": 104326076815143335,
                "mechanicalWheelGridEntityId": 86279095475440907,
                "centerInCoreRightUpForwardMeters": [-1.0, -0.8, 1.0],
                "wheelAxisInCoreFrame": [1.0, 0.0, 0.0],
                "wheelCenterWorld": [9, 19.2, 31],
                "tireCollisionWidthMeters": 0.625,
                "tireCollisionRadiusMeters": 0.675,
                "steeringEnabled": True,
                "maximumSteeringRadians": 0.261799,
                "currentSteeringRadians": 0,
                "geometrySource": "fixture collision dimensions",
                "contactPatchStatus": "unknown",
            }],
            "samples": [{
                "sampleId": "underside-conflict",
                "status": "Unknown",
                "reason": "sphere_boundary_and_point-ray_surface_distance_disagree",
                "probeOriginWorld": [10, 19, 30],
                "probeDirectionWorld": [0, 1, 0],
                "terrainSurfacePointWorld": [10, 19, 30],
                "terrainNormalWorld": [0, 1, 0],
                "chassisCollisionPointWorld": [10, 20, 30],
                "chassisCollisionNormalWorld": [0, -1, 0],
                "chassisEntityId": EXPECTED_W_GRID_ID,
                "pointRayClearanceMeters": 1.0,
                "probeBoundaryCenterLowerMeters": 0.8,
                "probeBoundaryCenterUpperMeters": 0.9,
                "physicsRayQueries": 1,
                "sphereOverlapQueries": 8,
            }, {
                "sampleId": "underside-unknown",
                "status": "Unknown",
                "reason": "no_physics_collision_hit_between_terrain_and_chassis",
                "probeOriginWorld": [10.5, 19, 30],
                "probeDirectionWorld": [0, 1, 0],
                "terrainSurfacePointWorld": [10.5, 19, 30],
                "terrainNormalWorld": [0, 1, 0],
                "chassisCollisionPointWorld": [0, 0, 0],
                "chassisEntityId": 0,
                "physicsRayQueries": 0,
                "sphereOverlapQueries": 0,
            }],
        }
        self.ground = {
            "schemaVersion": 2,
            "source": "SpaceEngineers.Physics.CastRay",
            "capturedAtUtc": "2026-10-28T18:31:25Z",
            "capturedSimulationTick": 5800,
            "coreEntityId": 159134837473620100,
            "rootGridEntityId": EXPECTED_W_GRID_ID,
            "referencePosition": [10, 20, 30],
            "referenceForward": [0, 0, 1],
            "referenceUp": [0, 1, 0],
            "sampleCount": 1,
            "terrainHits": 0,
            "otherHits": 1,
            "misses": 0,
            "sampleSetComplete": False,
            "physicalCollisionEnvelopeVerified": False,
            "samples": [{
                "hit": True,
                "surfaceKind": "static_grid",
                "groundRayStartWorld": [10, 19, 30],
                "groundRayEndWorld": [10, 10, 30],
                "hitPointWorld": [10, 18, 30],
                "surfaceNormal": [0, 1, 0],
                "hitEntityId": 123,
            }],
        }
        self.tape_path.write_text(json.dumps(self.tape))
        self.ground_path.write_text(json.dumps(self.ground))
        self.host_path.write_text(json.dumps({"run_id": "a" * 32, "summary": {"passing": 9, "total": 10}, "checks": []}))
        self.mod_path.write_text(json.dumps({"run_id": "a" * 32, "summary": {"passing": 7, "total": 10}, "checks": []}))
        self.agent_snapshot = {
            "schemaVersion": 1,
            "capturedAtUtc": "2026-10-28T18:31:20Z",
            "capturedSimulationTick": 5500,
            "runId": "b" * 32,
            "agents": [{
                "capturedSimulationTick": 5500,
                "coreEntityId": 159134837473620100,
                "rootGridEntityId": EXPECTED_W_GRID_ID,
                "physicalGrids": [{
                    "entityId": EXPECTED_W_GRID_ID,
                    "gridSizeMeters": 0.5,
                    "assemblyRole": "main_body",
                    "right": [1, 0, 0], "up": [0, 1, 0], "forward": [0, 0, -1],
                    "blocks": [{"worldCenter": [10, 20, 30], "min": [0, 0, 0], "max": [0, 0, 0]}],
                }],
            }],
        }
        self.agent_path.write_text(json.dumps(self.agent_snapshot))

    def tearDown(self):
        self.temp.cleanup()

    def test_separate_capture_ticks_remain_noncoherent(self):
        bundle = load_observations(self.tape_path, self.ground_path, "a" * 32,
                                   self.host_path, self.mod_path)
        self.assertFalse(bundle["coherence"]["coherentSnapshot"])
        self.assertFalse(bundle["coherence"]["sameSimulationTick"])
        self.assertEqual("UNKNOWN", bundle["scope"]["sweptVolume"])
        self.assertEqual("no_physics_collision_hit_between_terrain_and_chassis",
                         bundle["tape"]["samples"][1]["reason"])

    def test_exact_grid_and_run_binding_fail_closed(self):
        with self.assertRaisesRegex(ValueError, "pinned disposable W identity"):
            load_observations(self.tape_path, self.ground_path, "a" * 32,
                              expected_grid_id=EXPECTED_W_GRID_ID + 1)
        with self.assertRaisesRegex(ValueError, "host preflight run_id"):
            load_observations(self.tape_path, self.ground_path, "b" * 32, self.host_path)

    def test_ground_from_different_exact_grid_is_rejected(self):
        self.ground["rootGridEntityId"] += 1
        self.ground_path.write_text(json.dumps(self.ground))
        with self.assertRaisesRegex(ValueError, "exact W grid and Agent Core"):
            load_observations(self.tape_path, self.ground_path, "a" * 32)

    def test_agent_core_grid_proxy_requires_exact_identity_and_matching_tick(self):
        bundle = load_observations(self.tape_path, None, "a" * 32,
                                   agent_snapshot_path=self.agent_path)
        self.assertTrue(bundle["coherence"]["coherentSnapshot"])
        path = self.root / "agent-proxy.png"
        render_view(bundle, "three_quarter", path)
        self.assertTrue(path.read_bytes().startswith(b"\x89PNG\r\n\x1a\n"))
        self.agent_snapshot["agents"][0]["rootGridEntityId"] += 1
        self.agent_path.write_text(json.dumps(self.agent_snapshot))
        with self.assertRaisesRegex(ValueError, "exact W root grid"):
            load_observations(self.tape_path, None, "a" * 32,
                              agent_snapshot_path=self.agent_path)

    def test_named_and_custom_camera_views_emit_inspectable_png(self):
        bundle = load_observations(self.tape_path, self.ground_path, "a" * 32)
        for view in ("top", "front", "rear", "left", "right", "underside", "three_quarter", "probe_focus"):
            path = self.root / f"{view}.png"
            result = render_view(bundle, view, path, probe_id="underside-conflict")
            self.assertEqual((1500, 1050), (result["width"], result["height"]))
            self.assertTrue(path.read_bytes().startswith(b"\x89PNG\r\n\x1a\n"))
        path = self.root / "ground.png"
        result = render_ground_view(bundle, "top", path)
        self.assertEqual(5800, result["simulationTick"])
        self.assertTrue(path.read_bytes().startswith(b"\x89PNG\r\n\x1a\n"))
        custom = self.root / "custom.png"
        result = render_view(bundle, "custom", custom, camera_position=(10, 25, 36),
                             camera_target=(10, 20, 30), camera_up=(0, 1, 0))
        self.assertEqual("custom orthographic", result["projection"])
        self.assertTrue(custom.read_bytes().startswith(b"\x89PNG\r\n\x1a\n"))

    def test_probe_focus_keeps_probe_axis_visible_and_colors_conflict(self):
        bundle = load_observations(self.tape_path, None, "a" * 32)
        path = self.root / "probe-focus.png"
        render_view(bundle, "probe_focus", path, probe_id="underside-conflict")
        colors = set(Image.open(path).convert("RGB").getdata())
        self.assertIn((193, 122, 255), colors)  # query disagreement
        self.assertIn((255, 89, 100), colors)   # point-ray collision/contact

    def test_per_body_query_trace_reports_identity_transitions_without_contact_claims(self):
        sample = self.tape["samples"][0]
        sample.update({
            "pointRayQuery": {
                "recordingComplete": True,
                "returnedHitCount": 1,
                "hits": [{"entityId": 11, "gridEntityId": EXPECTED_W_GRID_ID}],
            },
            "sphereOverlapQueryTrace": [
                {"centerDistanceMeters": 0.0, "complete": True, "entities": []},
                {"centerDistanceMeters": 0.6, "complete": True, "entities": [
                    {"entityId": 11, "gridEntityId": EXPECTED_W_GRID_ID, "classification": "vehicle_chassis",
                     "entityKind": "cube_block", "componentRole": "agent_block:SmallArmor", "blockSubtype": "SmallArmor",
                     "aabbMinWorld": [9.8, 19.8, 29.8], "aabbMaxWorld": [10.2, 20.2, 30.2]},
                ]},
                {"centerDistanceMeters": 0.3, "complete": True, "entities": [
                    {"entityId": 11, "gridEntityId": EXPECTED_W_GRID_ID, "classification": "vehicle_chassis",
                     "entityKind": "cube_block", "componentRole": "agent_block:SmallArmor", "blockSubtype": "SmallArmor",
                     "aabbMinWorld": [9.8, 19.8, 29.8], "aabbMaxWorld": [10.2, 20.2, 30.2]},
                    {"entityId": 12, "gridEntityId": EXPECTED_W_GRID_ID, "classification": "vehicle_wheel_subgrid",
                     "entityKind": "cube_block", "componentRole": "vehicle_component:Suspension", "blockSubtype": "Suspension",
                     "aabbMinWorld": [10.3, 19.8, 29.8], "aabbMaxWorld": [10.7, 20.2, 30.2]},
                ]},
            ],
        })
        analysis = collision_query_summary(sample)
        self.assertTrue(analysis["allQueriesComplete"])
        self.assertTrue(analysis["pointRayAndSphereShareGrid"])
        self.assertFalse(analysis["contactPointAvailable"])
        self.assertFalse(analysis["physicalBodyIdAvailable"])
        self.assertEqual([11, 12], analysis["entitySetTransitions"][0]["enteredEntityIds"])
        self.tape_path.write_text(json.dumps(self.tape))
        bundle = load_observations(self.tape_path, None, "a" * 32)
        path = self.root / "per-body-focus.png"
        render_view(bundle, "probe_focus", path, probe_id="underside-conflict")
        self.assertTrue(path.read_bytes().startswith(b"\x89PNG\r\n\x1a\n"))


if __name__ == "__main__":
    unittest.main()
