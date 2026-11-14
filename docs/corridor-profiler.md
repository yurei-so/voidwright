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
derive collision results. When every route segment has valid left/right
distances, the trace calls the width profile `LOWER_BOUND`: those distances end
at the evaluator's observed-free-volume bounds, limited by conservative
projections of the same obstacle boxes used for its collision check. The
evaluator records their combined `availableWidthLowerBoundMeters`. This is a
lower bound inside the captured query volume, not a measurement of physical
corridor walls. Invalid obstacle geometry suppresses the profile; partial
stations remain UNKNOWN. The viewer plots the required width against the
recorded lower bound and keeps planned and executed paths distinct when both
are present in the trace input.

The map's route stations, swept bounds, station rows, and observed obstacle
shapes are keyboard- and pointer-selectable. The decision inspector shows the
selected evaluator station or obstacle together with the exact reason, route
and decision IDs, observation tick and age, source artifact, envelope, support,
and trajectory freshness/deviation/stopping gate inputs. It labels planner
occupancy as a separate evidence source; clicking a map object does not trigger
new geometry calculations.

## Evidence audit

The archive supports a planner-diagnostic replay, not a historical evaluator
profile:

| Evidence class | Present evidence | Boundary |
| --- | --- | --- |
| Already recorded and reconstructable | Archived Red events contain planner-local vehicle/target coordinates, route and validation status, frontier/edge/footprint rejection counters, terrain-probe counts, a bounded list of height samples, and 37 ordered sensor-range readings on the selected `red-route-revalidated` events. The replay displays only coordinates explicitly logged and exposes each event's raw counters and range array in its inspector. | These are planner and sensor records. Sensor readings are not converted to map-space obstacles; the historical camera pose/source revision is not bound well enough for that transform. |
| Computed internally but now exported by the offline diagnostic path | `VehicleAwareClearancePolicy` captures evaluator stations, swept bounds, obstacle identity/bounds, left/right lower bounds, support, observation age, and safety-gate inputs at its decision boundary. The viewer consumes those serialized fields without recomputing collision decisions. | Synthetic fixtures prove the current evaluator-to-viewer path. They do not reconstruct the historical Red evaluator state. |
| Not computed for the selected historical Red failure | Station-wise swept vehicle geometry, evaluator-owned lateral margins, continuous wheel-support evidence, and an exact obstacle tied to a clearance rejection. | No amount of rendering can recover these absent records from the route-validation counters. |
| Unavailable or unverifiable | The exact historical source/build revision is missing; no verified transform links planner-local x/z, camera bearings, and world coordinates; no evaluator-owned swept profile or route-bound wheel support was recorded. | A receipt-sized byte prefix now matches the receipt exactly, but the historic source and missing measurements cannot be recovered from that log. |

The separate W geometry observatory captures real vehicle/body and ground-ray
observations from W's pinned grid. Its reports document partial underside
samples, sphere/ray disagreements, 82 static-grid hits and zero voxel-terrain
hits in the ground scan, and incomplete continuous support. Those captures are
not Red's route, grid, or run and cannot supply its corridor widths or support.
See `docs/land-geometry-observatory.md` and the read-only artifacts under
`/home/alu52/github/vragecage-deploy-baseline-w/deployments/smooth-operator-w-20261028-drive-mode/geometry-observatory/`.

## Archived Red Truck replay

The archived run's pre-existing local copy,
`artifacts/smooth-operator-20261024-followup/red-route-revalidated/game.log`,
remains unchanged at 1,138,730 bytes and SHA-256
`d39358170a585c913d5b3f2b1beac54be29531eaa04f249b6bee04972af65dda`. The
receipt expects 1,133,503 bytes with SHA-256
`5a7200e5a54de242fc2471cc622a90e9ccefd7edfd4af329e828e226433e827d`. A
read-only check found the receipt's original worker path had since grown to
1,139,946 bytes with SHA-256
`4e9f56d1887e289bb3987a1f56cd48228540135e05d0f6189a50f83828999c3b`; its
first 1,133,503 bytes match the receipt digest exactly. Those bytes are
preserved separately as
`artifacts/smooth-operator-20261024-followup/red-route-revalidated/game.log.receipt-prefix-1133503`,
with provenance in `archive-provenance-receipt-prefix.json`. The old local copy
was not overwritten. Replays against the exact prefix live under
`artifacts/corridor-profiler-20261113/archived-red-receipt-exact/`. The exact
historical source revision is still unavailable, so these are receipt-bound
archived planner diagnostics, not current evaluator results.

Receipt-bound extraction finds 13 `route=nopath` records, all marked
`routeValidation=input-invalid`. They report 64 terrain probes per record and
63 or 64 surface hits, overwhelmingly on static-grid blocks; obstacle cells
are zero in 11 of 13 records. The planner reports 1,662–7,939
`heightUnknown` footprint rejections in these records. This is strong evidence
that the archived route search exhausted candidates because required surface
height data was unknown. It does not prove the real corridor was clear or
blocked. The log has no evaluator decision trace, exact swept footprint,
station-wise left/right profile, or route-bound wheel-support record; these
remain UNKNOWN and cannot be reconstructed faithfully from the route sketch.
In the same run, 132 later planner records report a valid route. The matching
receipt records `passed=true`, operation status `complete`, and the terminal
reason `arrival_radius_reached` at 4.951 m from target and 0.05 m/s after
48.35 seconds. The telemetry summary reports 108.227 m traveled, 47.584 m
displacement, steering saturation on 70/145 samples (48.3%), 47 reverse
samples, 21 brake samples, and 11 brake transitions. These are one run's
receipt-bound behavior metrics, not a repeated-run success rate or proof of
clearance. The receipt has `clean_shutdown=false`. A longer post-receipt copy
contains a preflight-deadline timeout after the arrival event; that later event
is kept separate from the receipt-sized log prefix and the terminal arrival.

The reproducible parser `tools/replay_archived_red_route.py` creates an
inspectable overlay for the pre-existing copy at
`artifacts/corridor-profiler-20261113/archived-red-route.html` and a separate
receipt-exact overlay at
`artifacts/corridor-profiler-20261113/archived-red-receipt-exact/archived-red-route.html`.
It draws the last logged planner sketch and only the matching `vehicleLocal`
position samples. It marks clearance, support, world transform, and continuous
execution as UNKNOWN. It records both log hashes and the mismatch rather than
silently treating the receipt as proof of this archive copy.

`tools/replay_archived_red_failures.py` now renders the archived `route=nopath`
and `routeValidation=input-invalid` events separately at
`artifacts/corridor-profiler-20261113/archived-red-failure-diagnostics.html`.
The receipt-exact counterpart is
`artifacts/corridor-profiler-20261113/archived-red-receipt-exact/archived-red-failure-diagnostics.html`.
For operation `28e334db714b6837e935066cf156e8f2`, the receipt-bound log contains 13
such events at ticks 28 through 268. The logged vehicle-local pose stays
`(25.185, 7.259)` at the recorded precision. Each event reports 64 terrain
probes, 63 or 64 surface hits, and between 1,662 and 7,939 footprint rejections
for unknown height. Events also retain the planner's frontier and rejection
counters, plus 37 ordered sensor ranges. The selectable event inspector exposes
those exact records. Eight sample coordinates per event are included in the
log; the map plots only those explicit samples and labels unresolved height
purple. This is evidence that missing height data invalidated those route
searches, not evidence that the physical corridor was clear or blocked. Sensor
ranges remain raw ordered values and are not drawn as world-space geometry.
The receipt-bound replay verifies both exact log digest and byte count. Width,
3D swept clearance, and wheel support remain UNKNOWN.

The event JSON now preserves `routeStatus=nopath` separately from
`status=input-invalid` and labels these records `failureClass=planner_input_invalid`
with `geometricTraversability=UNKNOWN`. The HTML summary and event inspector
state that an invalid planner input is not a geometric proof that the corridor
is blocked. Replaying the receipt-exact log prefix still yields 13 events and
a matching receipt hash; all 13 carry this classification. Output is under
`artifacts/corridor-profiler-20261113/reverification-20261114-classification/`.
This is a reporting clarification only: route selection, height handling, and
fail-closed geometry behavior are unchanged. The Python regression suite passes
81/81, including checks for the two distinct statuses and UNKNOWN
traversability.

Replay command:

```sh
python3 tools/replay_archived_red_failures.py \
  --log artifacts/smooth-operator-20261024-followup/red-route-revalidated/game.log \
  --receipt artifacts/smooth-operator-20261024-followup/red-route-revalidated/receipt.json \
  --operation 28e334db714b6837e935066cf156e8f2 \
  --json-output artifacts/corridor-profiler-20261113/archived-red-failure-diagnostics.json \
  --html-output artifacts/corridor-profiler-20261113/archived-red-failure-diagnostics.html
```

Replay command:

```sh
python3 tools/replay_archived_red_route.py \
  --log artifacts/smooth-operator-20261024-followup/red-route-revalidated/game.log \
  --receipt artifacts/smooth-operator-20261024-followup/red-route-revalidated/receipt.json \
  --operation 28e334db714b6837e935066cf156e8f2 \
  --output-dir artifacts/corridor-profiler-20261113
```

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

Read-only Agent Core observation now emits a bound two-sample motion record for
each enrolled assembly. It compares every reported physical-grid velocity,
position delta, and orientation-axis delta, and labels the result `drifting`,
`stable_at_samples`, or `unknown`. A stale interval may still identify drift
from fresh reported velocity, but it cannot establish pose stability. The
stable label explicitly means only the two sampled instants; it is not a
continuous stop proof and carries no control authority. The clone E captures
are reproduced as drifting from their measured 0.04566 m/s current velocity.
Core regression coverage includes drift, low-motion sampled instants, stale
samples, and incomplete grid coverage.

Global planner-result records now label their input as a
`2d_occupancy_hypothesis` and explicitly emit physical traversability,
full-route swept clearance, and full-route wheel support as `UNKNOWN`. The
planner map viewer displays those result fields beside the route, and defaults
missing fields in older logs to UNKNOWN. A found planar route therefore stays
visually separate from a physically validated route.

Each current planner-input trace header now carries
`routeTerrainEvidenceStatus=UNKNOWN` plus the exact reason: its 2D obstacle-cell
input contains no route-bound terrain-height or wheel-support samples. The
planner-belief viewer displays this boundary beside the map and preserves an
explicit UNKNOWN fallback for older traces. This does not alter route search;
it prevents a 2D proposal from looking like terrain coverage. Core and viewer
regressions verify both current and legacy trace handling.

The deterministic evaluator fixture matrix is in
`tests/fixtures/corridor-profiler/`. Inspectable viewer pages and screenshots
for traversable, narrow-valid, near-side-wall, blocked, stale-geometry, and
unknown-support cases are in `artifacts/corridor-profiler-20261113/`. The
unknown-support page shows that a bounded width lower bound can coexist with
overall decision UNKNOWN because support is independently unverified.

Clearance decision records now compare the evaluator candidate's first
movement segment with the next waypoint from its exact same-run global plan.
The trace emits the waypoint index/world position, heading delta, status, and
reason only when run/grid/input/map bindings, gravity-up, and candidate start
pose are verified. The 15-degree threshold is diagnostic; DIVERGENT does not
reject or authorize motion. The viewer renders the comparison beside the
evaluator result. Target equivalence and full-route clearance/support remain
UNKNOWN unless separately established by evaluator evidence. Synthetic
regression fixtures cover aligned, divergent, mismatched-binding,
incomplete-path, and invalid-gravity cases.

## Remaining integration work

- Capture a fresh evaluator decision trace and run-bound geometry record from a
  real Red Truck evaluation before claiming a measured route profile.
- Preserve the historical source/build revision gap; the receipt-sized log
  prefix is now hash-verified, but the original source revision remains
  unavailable and the longer copy still contains post-receipt records.
- Bind a reproducible source/build hash into that trace and correlate it with
  the deployed mod artifact.
- The current `GroundClearanceObservationProducer` uses
  `MyAPIGateway.Physics.CastRay` to capture actual hit positions, normals, and
  entity kinds for at most 128 gravity-down underbody samples, with a 12 m ray
  range and 300-tick publish interval. Its root-grid path is restricted to the
  supported grid ID `73396920176713659`. Clone E's tick-15100 capture reports
  82 static-platform hits, zero voxel-terrain hits, and incomplete sample
  coverage. These are local underbody observations, not a route-corridor
  terrain-height map or tire-support proof. The configured world snapshot
  remains absent. A route-corridor query must bind
  measured hit positions to the exact run, grid, gravity basis, tick, and
  sampled route footprint; missing coverage stays UNKNOWN and blocks route
  authorization. Do not reuse underbody samples as corridor-wide proof.
- Validate the margin-aware route behavior against the exact staged game build
  when the Space Engineers API assemblies and package root are available.

## Unknown evidence and acquisition plan

| Unknown | Current evidence and why it is unknown | Producing subsystem / smallest acquisition step | Authorization boundary |
| --- | --- | --- | --- |
| Red planner input, route, and waypoint linkage | Clone E had no enabled target. Read-only `VoidwrightSession` disables `labPreflight`; the existing no-actuator preview is pinned to W/Yellow, while the other route call is in the lab movement loop. | Add an opt-in Red-only observer path that reads a target and map, emits exact run/grid/input/map IDs, planner result, and waypoints, and has no actuator references. | Offline code and tests are within scope. Staging and starting a clone with a Red route target exceeds the prior discovery-only run; get explicit authorization before that runtime check. No vehicle movement. |
| Stationary pose and angular motion | Clone E root-grid speeds were 0.04956 and 0.04566 m/s; pose moved 0.0461 m and forward axis changed 0.582 degrees over 75 seconds. Cause and angular velocity are unknown. | The new read-only motion record compares synchronized pose, axes, and linear velocity. It does not capture angular velocity or stop/brake state and only calls low-motion results stable at sampled instants. | Offline code is covered. A new runtime capture requires an authorized disposable session. Do not issue a stop or brake command without separate approval. |
| Historical Red terrain height and occupancy | The receipt-exact archive has 13 `input-invalid` events and bounded unknown-height samples; no full map snapshot or exact historical producer revision exists. Samples with `obstacle=false` are not free-space proof. | A current Red observer must export complete, hash-bound terrain/occupancy input, distinguishing voxel, static-grid, and unknown cells with tick and transform. | Offline replay is in scope. A new runtime scan requires explicit authorization for the disposable clone; no movement. |
| Red swept clearance and physical envelope | No Red evaluator trace exists. Clone E's geometry tape measured 0/8 samples because sphere-boundary and point-ray results disagreed. | Resolve the query disagreement; validate physical chassis and wheel extents, then capture evaluator-owned swept bounds and station widths on the exact candidate. | Offline diagnostics are in scope. Any clone load for new capture needs explicit approval; UNKNOWN remains fail-closed. |
| Route-bound wheel support | Clone E recorded 82 underbody hits on static platform grid `99675655745061276`, zero voxel hits, incomplete coverage; these points do not establish loaded tire contact or continuous route support. | The support producer must sample every wheel footprint along candidate and stopping stations, bind each result to run/grid/tick, and preserve gaps as UNKNOWN. | Read-only physics queries require a disposable runtime approval. No propulsion or steering command. |
| Executed path and navigation reliability | Clone E had no operation or movement command. The archive contains one receipt-reported arrival but no matched evaluator trace or repeated-run rate. | After route/evaluator evidence is available, run a separately approved bounded movement experiment with planned/executed telemetry and explicit stop/rollback gates; repeat only under approved plans. | Not authorized by the current clone-discovery scope. Each vehicle movement requires a separate exact test-plan approval. |
