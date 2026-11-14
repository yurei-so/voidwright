import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import replay_archived_red_failures


class ArchivedRedFailureReplayTests(unittest.TestCase):
    def test_extracts_only_matching_invalid_no_route_events_and_explicit_samples(self):
        log = "\n".join([
            "2026-10-24 06:45:50 Voidwright evidence: type=depth-controller operation=op-a status=progress elapsedTicks=28 route=nopath;planning=kinematic=nopath;expanded=528;routeValidation=input-invalid;vehicleLocal=25.185,7.259;targetLocal=-25.185,-7.259;edgeReject(integrate,startMargin,startUnknown,sampleMargin,sampleUnknown,clearance,endpoint,heightUnknown,footprintBlocked)=0,0,0,0,0,0,0,0,0;footprintReject(outside,unobserved,obstacle,heightUnknown,stepHeight)=0,0,0,1662,0;terrainProbe=casts=64;surfaceHits=64;nonVoxelHits=0;noHits=0;unobserved=0;obstacleCells=0;inferredHeights=0;staticGridCandidates=1;staticGridLineBlocks=64;staticGridExact=64;staticGridCellFallbacks=64;staticGridRejectedFaces=0;requestedUnknown=0;last=static-grid-block-123;missingSurfaceHeightCells=cell=92,78;local=24,-4;observed=1;obstacle=0;heightKnown=0;heightSource=none;attempt=none;surface=none;wheelbaseMeters=3",
            "2026-10-24 06:45:51 Voidwright evidence: type=depth-controller operation=op-a status=progress elapsedTicks=48 route=found;planning=kinematic=found;routeValidation=valid;vehicleLocal=25,8",
            "2026-10-24 06:45:52 Voidwright evidence: type=depth-controller operation=op-b status=progress elapsedTicks=28 route=nopath;routeValidation=input-invalid;vehicleLocal=0,0",
        ])

        failures = replay_archived_red_failures.extract_failures(log, "op-a")

        self.assertEqual(len(failures), 1)
        self.assertEqual(failures[0]["expanded"], 528)
        self.assertEqual(failures[0]["footprintReject"]["heightUnknown"], 1662)
        self.assertEqual(failures[0]["terrainProbe"]["surfaceHits"], 64)
        self.assertEqual(failures[0]["unknownHeightSamples"], [{
            "cellX": 92, "cellZ": 78, "x": 24.0, "z": -4.0,
            "observed": True, "obstacle": False, "heightKnown": False,
            "heightSource": "none", "attempt": "none", "surface": "none",
        }])

    def test_report_and_map_keep_clearance_unknown_and_report_hash_mismatch(self):
        line = "Voidwright evidence: type=depth-controller operation=op-a elapsedTicks=28 route=nopath;expanded=528;routeValidation=input-invalid;vehicleLocal=1,2;targetLocal=3,4;footprintReject(outside,unobserved,obstacle,heightUnknown,stepHeight)=0,0,0,7,0;terrainProbe=casts=8;surfaceHits=8;missingSurfaceHeightCells=cell=1,2;local=1,2;observed=1;obstacle=0;heightKnown=0;heightSource=none;attempt=none;surface=none;wheelbaseMeters=3"
        report = replay_archived_red_failures.build_report(
            line.encode(), {"game_log_sha256": "different", "game_log_bytes": 1}, "op-a", "fixture.log")

        page = replay_archived_red_failures.render(report)
        self.assertFalse(report["archive"]["receiptHashMatchesArchiveCopy"])
        self.assertIn("UNKNOWN: archived route failures contain no evaluator-owned station widths", page)
        self.assertIn("Magenta means the captured record said height was unknown", page)
        self.assertIn("DOES NOT MATCH", page)
        self.assertIn("height-unknown rejects", page)


if __name__ == "__main__":
    unittest.main()
