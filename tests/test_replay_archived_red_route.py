import hashlib
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from replay_archived_red_route import build_replay


class ArchivedRedRouteReplayTests(unittest.TestCase):
    def test_pairs_latest_found_sketch_with_only_matching_position_samples(self):
        operation = "0123456789abcdef0123456789abcdef"
        text = "\n".join([
            f"operation={operation} route=found routeSketch=0,0|2,0 vehicleLocal=0,0",
            f"operation={operation} route=found routeSketch=0,0|2,0 vehicleLocal=1,0",
            f"operation={operation} route=found routeSketch=3,0|5,0 vehicleLocal=3,0",
            f"operation={operation} route=found routeSketch=3,0|5,0 vehicleLocal=4,0",
        ])
        digest = hashlib.sha256(text.encode()).hexdigest()
        trace = build_replay(text, {"game_log_sha256": digest, "game_log_bytes": len(text)}, operation)
        self.assertEqual(trace["status"], "UNKNOWN")
        self.assertEqual(trace["candidatePath"], [
            {"x": 3.0, "y": 0.0, "z": 0.0}, {"x": 5.0, "y": 0.0, "z": 0.0}])
        self.assertEqual(len(trace["executedPath"]), 2)
        self.assertEqual(trace["executedPath"][0]["x"], 3.0)
        self.assertEqual(trace["lateralWidthProfile"]["status"], "UNKNOWN")
        self.assertTrue(trace["archiveEvidence"]["receiptHashMatchesArchiveCopy"])
        self.assertIn("receipt-bound log bytes verified", trace["sourceBuildHash"])
        self.assertEqual(trace["archiveEvidence"]["selectedRouteLogLine"], 3)

    def test_preserves_receipt_hash_mismatch_as_provenance_gap(self):
        operation = "0123456789abcdef0123456789abcdef"
        text = f"operation={operation} route=found routeSketch=0,0|1,0 vehicleLocal=0,0"
        trace = build_replay(text, {"game_log_sha256": "0" * 64}, operation)
        self.assertFalse(trace["archiveEvidence"]["receiptHashMatchesArchiveCopy"])
        self.assertNotEqual(trace["sourceArtifactHash"], "0" * 64)

    def test_requires_both_receipt_digest_and_byte_count_to_match(self):
        operation = "0123456789abcdef0123456789abcdef"
        text = f"operation={operation} route=found routeSketch=0,0|1,0 vehicleLocal=0,0"
        digest = hashlib.sha256(text.encode()).hexdigest()
        trace = build_replay(text, {"game_log_sha256": digest,
                                    "game_log_bytes": len(text) + 1}, operation)
        self.assertFalse(trace["archiveEvidence"]["receiptHashMatchesArchiveCopy"])
        self.assertIn("supplied log copy does not match receipt", trace["sourceBuildHash"])


if __name__ == "__main__":
    unittest.main()
