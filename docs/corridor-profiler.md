# Corridor profiler status

## Current evidence path

`VehicleAwareClearancePolicy.Evaluate` attaches a `VehicleClearanceDecisionTrace`
to the same evaluator result used by callers. The trace records route and decision
identity, run binding, tick, coordinate frame, build and artifact provenance,
candidate path, per-segment swept bounds and stations, obstacle identity and
bounds for a blocking segment, free-space bounds, wheel-support evidence, and
explicit unknown regions. Missing provenance or measurements serialize as
UNKNOWN/null instead of inferred values.

`tools/clearance_trace_viewer.py` displays those recorded values. It does not
derive collision results or clearance widths. A width profile remains UNKNOWN
unless the evaluator supplies valid left/right measurements. The viewer keeps
planned and executed paths distinct when both are present in the trace input.

## Archived Red Truck replay

The archived run is
`artifacts/smooth-operator-20261024-followup/red-route-revalidated/game.log`.
The operation receipt identifies the archived game log hash and staged mod
tree, but it does not provide the source revision hash for the exact planner
implementation that emitted the route-failure counters. The current checkout
does not contain the implementation that emits those counter names, so the
historic counters are treated as source-reported diagnostics, not reinterpreted
as current evaluator results.

Offline extraction finds 13 `route=nopath` records, all marked
`routeValidation=input-invalid`. They report 64 terrain probes per record and
63 or 64 surface hits, overwhelmingly on static-grid blocks; obstacle cells
are zero in 11 of 13 records. The planner reports 1,662–7,939
`heightUnknown` footprint rejections in these records. This is strong evidence
that the archived route search exhausted candidates because required surface
height data was unknown. It does not prove the real corridor was clear or
blocked. The log has no evaluator decision trace, exact swept footprint,
station-wise left/right profile, or route-bound wheel-support record; these
remain UNKNOWN and cannot be reconstructed faithfully from the route sketch.

The inspectable archived route view remains at
`artifacts/red-route-evidence-strip/archived-red-route.html`. It intentionally
shows the planner sketch and unknown clearance/support instead of fabricating a
measured corridor profile.

## Offline navigation improvement

`LandHybridRoutePlanner` can now apply `LandRouteMotionContract.ClearanceMarginMeters`
as an additional planar expansion of the vehicle footprint when checking map
edges and occupied cells. The live route-search caller passes the existing
0.15 m evaluator collision margin. This makes the 2D route proposal more
conservative and reduces candidates that the later evaluator would reject for
the configured margin. It does not prove 3D obstacle clearance or wheel
support; those still require fresh evaluator evidence.

The core suite covers a narrow-map case where the unpadded footprint fits and
the margin-expanded footprint is rejected, plus a narrow gate where the
margin-aware planner selects a longer route through a wider detour. The route
planner also continues to be tested against its finite-radius barrier fixture.

## Remaining integration work

- Capture a fresh evaluator decision trace and run-bound geometry record from a
  real Red Truck evaluation before claiming a measured route profile.
- Bind a reproducible source/build hash into that trace and correlate it with
  the deployed mod artifact.
- Supply a terrain-height acquisition path when the planner receives static-grid
  ray hits without a measured surface height; unknown height must continue to
  fail closed.
- Validate the margin-aware route behavior against the exact staged game build
  when the Space Engineers API assemblies and package root are available.
