#!/usr/bin/env python3
"""Replay recorded Red Truck route and position fields without inventing geometry."""
import argparse
import hashlib
import json
import re
from pathlib import Path

import clearance_trace_viewer


OPERATION_RE = re.compile(r"operation=([0-9a-f]{32})")
ROUTE_RE = re.compile(r"route=(found|nopath)")
SKETCH_RE = re.compile(r"routeSketch=([^; ]+)")
POSE_RE = re.compile(r"vehicleLocal=(-?[0-9.]+),(-?[0-9.]+)")


def build_replay(log_text, receipt, operation_id, source_log="UNKNOWN", source_hash=None, source_bytes=None):
    encoded = log_text.encode("utf-8")
    log_hash = source_hash or hashlib.sha256(encoded).hexdigest()
    expected_hash = receipt.get("game_log_sha256")
    byte_count = source_bytes if source_bytes is not None else len(encoded)
    receipt_log_match = expected_hash == log_hash and receipt.get("game_log_bytes") == byte_count

    records = []
    for line_number, line in enumerate(log_text.splitlines(), 1):
        operation = OPERATION_RE.search(line)
        route = ROUTE_RE.search(line)
        sketch = SKETCH_RE.search(line)
        if operation and operation.group(1) == operation_id and route and route.group(1) == "found" and sketch:
            records.append((line_number, sketch.group(1)))
    if not records:
        raise ValueError("no found route sketch for the requested operation")

    selected_sketch = records[-1][1]
    selected_line = next(line for line, sketch in records if sketch == selected_sketch)
    waypoints = []
    for point in selected_sketch.split("|"):
        try:
            x, z = (float(value) for value in point.split(",", 1))
        except (ValueError, TypeError):
            raise ValueError("malformed routeSketch point")
        waypoints.append({"x": x, "y": 0.0, "z": z})

    executed = []
    lines = log_text.splitlines()
    for line_number, line in enumerate(lines, 1):
        operation = OPERATION_RE.search(line)
        sketch = SKETCH_RE.search(line)
        pose = POSE_RE.search(line)
        if (line_number < selected_line or not operation or operation.group(1) != operation_id or
                not sketch or sketch.group(1) != selected_sketch or not pose):
            continue
        point = {"x": float(pose.group(1)), "y": 0.0, "z": float(pose.group(2))}
        if executed and (point["x"], point["z"]) == (executed[-1]["x"], executed[-1]["z"]):
            continue
        executed.append(point)
    if not executed:
        raise ValueError("no vehicleLocal position samples match the selected route interval")

    return {
        "schema": "voidwright.clearance-decision-trace.v1",
        "runId": "archived-red-operation-" + operation_id,
        "sessionId": None,
        "fixtureId": "archive-replay-red-route-revalidated",
        "instance": "archived-red-route-revalidated",
        "gridId": 99675655745061276,
        "controllerId": 109757373872418233,
        "decisionTick": None,
        "observationTick": None,
        "coordinateFrame": "archived planner-local ground plane (logged x/z axes); y=0 is display-only, not world orientation",
        "units": "meters",
        "gravityUpKnown": False,
        "gravityUp": {"x": 0, "y": 0, "z": 0},
        "routeId": "archived-route-sketch-line-" + str(selected_line),
        "decisionId": "UNKNOWN: archived clearance decision was not logged",
        "candidate": "archived-planner-route-sketch",
        "status": "UNKNOWN",
        "reasonCode": "archived_evaluator_trace_unavailable",
        "summary": "This page overlays the last recorded planner sketch with sampled vehicleLocal positions from the matching route interval. It does not reconstruct a clearance decision or continuous executed trajectory.",
        "observationSource": "archived Space Engineers game log; planner and pose fields only",
        "envelopeVersion": "UNKNOWN: not recorded",
        "obstacleIdentity": None,
        "vehicleBoundingRadiusMeters": None,
        "collisionMarginMeters": None,
        "minimumClearanceLowerBoundMeters": None,
        "supportConfidence": None,
        "supportVerified": False,
        "supportCapturedTick": None,
        "supportEvidenceSource": "UNKNOWN: archived wheel-support trace unavailable",
        "conflictSegment": -1,
        "candidatePath": waypoints,
        "executedPath": executed,
        "executedPathEvidence": "Sampled vehicleLocal positions from the selected route interval; samples are not continuous ground truth.",
        "observedFreeVolumes": [],
        "observedObstacles": [],
        "unknownRegions": [
            "evaluator clearance decision absent", "exact swept vehicle envelope absent",
            "obstacle geometry absent", "wheel support evidence absent",
            "world transform and gravity-up axis absent",
            "vehicleLocal samples do not prove continuous executed trajectory"],
        "segments": [],
        "lateralWidthProfile": {"status": "UNKNOWN", "measuredSegments": 0,
                                "totalSegments": 0,
                                "reason": "No evaluator-owned width or margin evidence exists in this archived run."},
        "sourceBuildHash": "UNKNOWN: receipt-bound log bytes verified; exact source revision is unavailable"
            if receipt_log_match else
            "UNVERIFIED: receipt staged mod tree sha256=" + str(receipt.get("staged_mod_tree_sha256", "UNKNOWN")) +
            "; source revision unavailable and supplied log copy does not match receipt",
        "sourceArtifactHash": log_hash,
        "archiveEvidence": {"sourceLog": source_log, "sourceLogSha256": log_hash,
                            "sourceLogBytes": byte_count,
                            "receiptGameLogSha256": expected_hash,
                            "receiptGameLogBytes": receipt.get("game_log_bytes"),
                            "receiptHashMatchesArchiveCopy": receipt_log_match,
                            "stagedModTreeSha256": receipt.get("staged_mod_tree_sha256"),
                            "stagedModSourcesSha256": (receipt.get("staged_mod") or {}).get("sources_sha256"),
                            "selectedRouteLogLine": selected_line,
                            "selectedRouteSketch": selected_sketch,
                            "executionPositionSamples": len(executed)}
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--log", type=Path, required=True)
    parser.add_argument("--receipt", type=Path, required=True)
    parser.add_argument("--operation", required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    args = parser.parse_args()
    log_bytes = args.log.read_bytes()
    log_text = log_bytes.decode("utf-8", errors="replace")
    receipt = json.loads(args.receipt.read_text())
    trace = build_replay(log_text, receipt, args.operation, str(args.log),
                         hashlib.sha256(log_bytes).hexdigest(), len(log_bytes))
    args.output_dir.mkdir(parents=True, exist_ok=True)
    json_path = args.output_dir / "archived-red-route.json"
    html_path = args.output_dir / "archived-red-route.html"
    json_path.write_text(json.dumps(trace, indent=2) + "\n")
    html_path.write_text(clearance_trace_viewer.render(trace))
    print(json_path)
    print(html_path)


if __name__ == "__main__":
    main()
