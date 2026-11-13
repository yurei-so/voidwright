# Corridor profiler status

The clearance policy now attaches `VehicleClearanceDecisionTrace` to each
`VehicleAwareClearancePolicy.Evaluate` result. `ToJson()` exports that same
decision, candidate path, envelope radius/margin, observed free-space bounds,
obstacle bounds/identity, support confidence, conflict segment, and unknown
regions. The trace labels its coordinate-frame identity, lateral width profile,
build hash, and source-artifact hash UNKNOWN when those values were not supplied.
It does not claim that a bounding sphere is a detailed wheel/body footprint.

`tools/clearance_trace_viewer.py` renders the recorded path and observed obstacle
bounds in the trace's gravity-aligned display plane. It highlights an obstacle only when the evaluator returned BLOCKED and
the obstacle identity matches the decision. The viewer performs no collision or
width calculations. Station-wise left/right margins remain UNKNOWN.

## Deterministic evaluator fixtures

The core suite can export five JSON records by setting
`VOIDWRIGHT_TRACE_FIXTURE_DIR` while running `Voidwright.CoreTests`: traversable,
narrow-valid, blocked, stale-geometry, and unknown-support. The narrow-valid
fixture tests a tight observed free-space bound; the evaluator returns its own
TRAVERSABLE decision and labels its diagnostic band NARROW when either measured
side margin is no greater than the envelope's configured collision margin.
This band is display metadata and does not change the traversal decision.

The archived Red Truck log at
`artifacts/smooth-operator-20261024-followup/red-route-revalidated/game.log`
contains planner route sketches, terrain probe summaries, and per-operation
controller telemetry. It does not contain a `VehicleClearanceDecisionTrace`,
station-wise corridor width, exact swept footprint, or a bound relation from a
route sketch to the later wheel-support geometry. Those values cannot be
reconstructed faithfully from that log. The prior eight-waypoint map remains a
planner sketch only; it is not a clearance profile.

## Remaining integration work

- Bind coordinate-frame identity, route/segment IDs, simulation decision tick,
  build hash, and source artifact hash at the caller that has those authorities.
- Preserve per-segment swept bounds from the clearance evaluator if exact
  rejection geometry is needed. The current trace records path and conflicting
  obstacle, but not the computed swept bounds or exact along-segment interval.
- The current evaluator uses a conservative spherical envelope; station-wise
  left/right width/margin and a detailed swept polygon are not computed.
- Add archived-run reconstruction only after a real evaluator trace and matching
  run-bound geometry artifacts exist. Do not infer it from sensor rays.
