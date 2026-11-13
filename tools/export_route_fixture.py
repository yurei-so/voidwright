#!/usr/bin/env python3
"""Export a source-bound planar planner fixture from an immutable W snapshot."""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("snapshot", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    snapshot = json.loads(args.snapshot.read_text())
    identity = dict(snapshot)
    snapshot_id = identity.pop("snapshotId")
    identity["snapshotId"] = None
    actual = hashlib.sha256(json.dumps(identity, sort_keys=True, separators=(",", ":"),
                                       allow_nan=False).encode()).hexdigest()
    if actual != snapshot_id or snapshot.get("state") != "stopped":
        raise ValueError("snapshot is not immutable stopped W evidence")
    plans = [p for p in snapshot["plannerTrajectories"]
             if p["status"] == "RECORDED_PLANNER_ROUTE"]
    if not plans:
        raise ValueError("snapshot lacks a complete recorded route")
    plan = plans[-1]
    geometry = plan["sourceGeometry"]
    cells = snapshot["geometry"]["platformCells"]
    xs = [row["cell"][0] for row in cells]
    zs = [row["cell"][2] for row in cells]
    displacement = [a - b for a, b in zip(plan["targetWorld"], geometry["mapOrigin"])]
    goal = [sum(a * b for a, b in zip(displacement, geometry[axis]))
            for axis in ("mapAxisX", "mapAxisZ")]
    fixture = {
        "schema": "voidwright.offline-route-fixture.v1",
        "snapshotId": snapshot_id,
        "sourceHashes": snapshot["sourceHashes"],
        "planId": plan["planId"],
        "sourceLogSha256": plan["sourceLogSha256"],
        "start": plan["poses"][0]["plannerPlane"],
        "headingRadians": plan["poses"][0]["headingRad"],
        "goal": goal,
        "bounds": [(min(xs)-1)*geometry["cellM"], (max(xs)+1)*geometry["cellM"],
                   (min(zs)-1)*geometry["cellM"], (max(zs)+1)*geometry["cellM"]],
        "cellMeters": geometry["cellM"],
        "halfWidthMeters": geometry["halfWidthM"],
        "halfLengthMeters": geometry["halfLengthM"],
        "turningRadiusMeters": geometry["turningRadiusM"],
        "arrivalRadiusMeters": plan["arrivalRadiusM"],
        "primitiveLengthMeters": 1.8,
        "maximumExpandedStates": 50000,
        "obstacleCells": [row["cell"][::2] for row in cells
                          if row["layer"] == "raised-cell"],
        "recorded": {
            "pathMeters": plan["poses"][-1]["cumulativeM"],
            "poses": len(plan["poses"]),
            "reverseMeters": sum(p["segmentM"] for p in plan["poses"] if p["gear"] < 0)
        },
        "legRemainingMeters": snapshot["mission"]["legRemainingM"],
        "circuitRemainingMeters": snapshot["mission"]["totalRemainingM"],
        "recoveryLimitMeters": 2.0
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(fixture, indent=2) + "\n")
    print(args.output)


if __name__ == "__main__":
    main()
