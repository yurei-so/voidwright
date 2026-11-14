# Red Truck corridor profiler: offline evidence path

## What each record means

`land-route-search-input` records capture the exact planar input passed to `LandHybridRoutePlanner`: map basis and bounds, the measured support-plane reference, vehicle half-width/length and minimum turning radius, start/goal/heading, planner limits, motion contract, and a hash of the planner's occupied cells. One bounded cell snapshot is emitted per static map and later search inputs reference it by `mapSnapshotId`.

The cell set is planner belief derived from static support-grid blocks above the measured support plane. Empty cells are not proof of free space. These records do not establish 3D swept clearance, wheel support, or traversal permission. Evaluator-owned `VehicleClearanceDecisionTrace` records remain the source for per-segment width lower bounds and collision decisions.

`land-global-route` and `land-forward-opportunity-result` link their result to `inputId`. The first planner collision rejection reports its sampled pose and, when an occupied cell caused it, the exact planner cell coordinate. It is a diagnostic of a rejected primitive, not proof that this cell alone explains a no-route result.

The planner-belief viewer marks the first rejected sampled pose with a magenta crosshair, including map-boundary rejections that have no occupied cell. The crosshair is derived from the planner's recorded `(x,z,heading)` sample; it is not obstacle geometry or a clearance result. The occupied-cell outline remains a separate marker and appears only when the planner names that cell.

Replay binding is exact-run and exact-grid as well as exact-input and plan ID. Route results and occupancy snapshots must match the selected input's run and grid, and waypoint records must match the result's run, grid, and plan. A complete route requires unique, finite waypoint indices `0..N-1`; when records are missing or ambiguous, the viewer leaves gaps in the drawn path, omits the full-route distance profile, and labels it incomplete instead of connecting across missing poses. When world coordinates are recorded, replay checks `world = mapOrigin + mapAxisX*x + mapAxisZ*z` within 0.0001 m and reports whether the planar axes are unit and within the producer's 0.02 orthogonality bound. The evaluator viewer draws the global route in world space only when this transform matches for every pose.

Newer route-result records also split rejected motion primitives into `rejectedOccupiedCellPrimitives` and `rejectedMapBoundaryPrimitives`; their sum equals `rejectedCollisionPrimitives`. This distinguishes observed-map occupancy rejections from search-boundary rejections over the full search, rather than inferring the cause from the first rejected sample. Start-pose collision is reported separately and is not counted as a motion primitive. Older records render a missing split as `UNKNOWN`, not zero.

The evaluator trace also records observation age and limit, maximum start-pose error, trajectory reference identity, deviation and stopping-distance bounds, and the observed vehicle reference identity/position. The viewer's station/obstacle inspector presents these as recorded gate inputs, or UNKNOWN when an older trace predates them.

When an evaluator decision is emitted while a completed global route is cached for the same run, it carries the exact planner `planId`, `inputId`, map snapshot ID, route status, and target. The relation is explicitly `same-run cached global-plan context only`: it does not prove target equivalence, pointwise route overlap, or evaluator coverage of the full plan. The clearance viewer overlays global route poses only when run, plan, input, and map-snapshot IDs match and the gravity projection is known. That cyan dashed line is planner belief, while colored local stations remain the evaluator's decision. Missing bindings or pose records stay UNKNOWN.

## Evaluator acquisition and station profile

`WorldDataTripwireProducer.Evaluate` supplies the candidate reference path, conservative vehicle envelope, per-block external-grid bounds, observed query volume, and support observations. `CollectWorldObstacles` captures bounded entity/block geometry. `VerifyGroundAndBody` runs collision and wheel-contact probes along the candidate and stopping stations. `VehicleAwareClearancePolicy.EvaluateCore` is the authoritative decision point: it builds a swept bound at each route station, checks captured obstacles, checks query-volume coverage and support, and calculates left/right lower bounds and margins from the same evidence.

Before this change, a swept collision returned before that station's width calculation, so the trace could name a blocked segment and obstacle but lose a measurable lateral margin. The evaluator now records the first collision and finishes the current station's profile before returning `BLOCKED`. It does not continue profiling beyond the first offending station. Support/chassis failures that occur before this evaluator remain explicit partial traces with the upstream failure and measured chassis/support fields; they do not gain invented lateral or 3D clearance.

`WorldDataTripwireProducer` emits bounded `type=land-clearance-decision data=<json>` records at decision changes, meter-scale route movement, and periodic refresh. Defaults are 65,536 UTF-8 bytes and 192 attempted records per run. Each captured trace also caps path points at 64, free-volume records at 8, obstacle records at 16, station records at 64, and unknown-region strings at 32. Every omitted count is serialized; a truncated station profile is `PARTIAL`. Payload and run-budget omissions are separate `land-clearance-decision-omitted` events with reason and byte/sequence receipts. The recorder does not change permission or motion. Game logs can be passed straight to the viewer; `--decision-id` selects an exact decision, otherwise it renders the latest valid trace:

```sh
python3 tools/clearance_trace_viewer.py path/to/game.log output.html --decision-id RUN:TICK:CANDIDATE
```

The viewer only renders evaluator fields. Green route stations require both evaluator `TRAVERSABLE` status and verified support; a route with unknown support is gray even if obstacle-side widths were measured. Narrow stations are yellow, evaluator collisions red, and remaining uncertainty gray/dashed. Width values are lower bounds inside the captured query volume, further limited by conservative obstacle projections; they are not physical wall locations. Wheel support and chassis clearance have separate status, reason, source, and measurement fields. The normal package build stamps the Git revision and a SHA-256 of the staged package input tree into `VehicleClearanceBuildInfo`; source-only or unstamped builds keep both fields explicitly UNKNOWN.

## Offline replay

Build the bounded replay tool from this checkout and replay a captured complete trace:

```sh
dotnet run --project tools/RoutePlannerOffline/RoutePlannerOffline.csproj -- \
  --search-input path/to/game.log RUN:input:N output.json
python3 tools/route_search_trace_viewer.py path/to/game.log RUN:input:N output.html
```

The replayer verifies the cell count and SHA-256 before running the current checkout's planner against those exact inputs. `replayMatches` requires recorded status/reason, path length (within 0.00001 m), and expanded-state count to match; source-build drift can make a mismatch meaningful. It refuses an incomplete or hash-mismatched map. The viewer renders the logged cells, route poses, modeled vehicle footprint, and first planner-rejected cell; it performs no collision or clearance computation. Its width strip reports the required vehicle width and keeps available width, 3D clearance, and ground support explicitly UNKNOWN.

The route-search viewer also lists the measurement missing behind each UNKNOWN field, the subsystem that must produce it, and the same-run evidence needed to acquire it. It distinguishes a missing planner result, incomplete occupancy snapshot, incomplete waypoint sequence, absent route-bound terrain, 3D swept-clearance profile, lateral-width margins, and per-wheel support. This explanation uses only trace presence and logged statuses; it does not reconstruct geometry. The offline view issues no vehicle command, and a new runtime start or deployment still requires separate authorization.

## Archived Red Truck limitation

The archived Red run can be overlaid with its last route sketch and sampled positions, but it contains no evaluator-owned width or margin measurements, no complete planner obstacle-cell snapshot, and no linked route-search input from the new schema. Its width profile is therefore UNKNOWN. The checked-in local log copy still differs from the receipt, but a read-only inspection found that the receipt-sized prefix of the longer original worker log matches both recorded byte count and SHA-256. The old copy remains unchanged; the exact prefix is stored separately at `artifacts/smooth-operator-20261024-followup/red-route-revalidated/game.log.receipt-prefix-1133503`, with provenance in the adjacent `archive-provenance-receipt-prefix.json`. Receipt-exact route and failure views are under `artifacts/corridor-profiler-20261113/archived-red-receipt-exact/`. The failure view shows 13 early input-invalid no-route events, followed by valid route records and the receipt's arrival event. It displays only logged terrain-height samples and raw sensor ranges; it does not turn them into obstacle or clearance geometry.

The matching receipt reports `passed=true`, completion at 4.951 m from target and 0.05 m/s, but also `clean_shutdown=false`. A longer post-receipt copy contains a later preflight-deadline timeout; that event is not inside the receipt-sized byte prefix. This is one actual archived run with separate arrival and cleanup outcomes. It is not evidence of reliable repeated navigation, and it has no matched evaluator width, swept-clearance, or wheel-support trace. Its exact historical source revision remains unavailable.

## Synthetic example

`tests/fixtures/corridor-profiler/synthetic-planner-search.log` exercises a finite-radius route around a synthetic seven-cell barrier. Its vehicle dimensions and obstacle map belong only to that fixture. The rendered example under `artifacts/corridor-profiler-20261113/synthetic-planner-search.html` demonstrates the viewer and first-rejection marker; it is not Red Truck evidence.

On the checked-in fixture, exact replay currently matches the recorded status/reason, 13.947 m route length, and 183 expanded states. The planner took a detour around the barrier after rejecting 105 motion primitives; the first sampled rejected primitive intersects planner cell `(0, 0)`. This shows what the trace can explain about the planner's 2D belief, while the viewer correctly leaves physical clearance and support UNKNOWN.

The updated replay reports that synthetic case as 105 occupied-cell primitive rejections, 0 map-boundary primitive rejections, and 105 total. This is an exact breakdown of that planner search only; it does not establish any physical Red Truck corridor geometry.

The same synthetic log now carries an explicit UNKNOWN reason for absent route-bound terrain and support samples. The updated viewer artifact is `artifacts/corridor-profiler-20261114/route-search-evidence-gaps-r3.html`; its evidence-gap panel names the missing measurement, producing subsystem, and required same-run acquisition without reconstructing geometry.

The evaluator fixture matrix also includes a narrow but valid passage and an insufficient-width passage. In the latter, the evaluator identifies `intruding-side-wall` at station `0.000–2.000 m`, reports a required width of `1.200 m`, available lower bound `1.020 m`, and a `-0.200 m` right margin, then marks that interval `BLOCKED`. This is synthetic, evaluator-produced evidence, not Red Truck telemetry. The seven checked-in traces are emitted by the C# core evaluator test itself; `test_checked_in_fixture_matrix_matches_current_csharp_evaluator` regenerates them into a temporary directory and byte-compares every artifact. This keeps the viewer examples aligned with the active trace schema and evaluator output. Planner linkage fields remain explicitly UNKNOWN in these fixtures because no same-run global plan is attached. The interactive artifact is `artifacts/corridor-profiler-20261113/insufficient-width.html`; its screenshot is `artifacts/corridor-profiler-20261113/insufficient-width.png`.

### Bounded navigation comparison

`tests/fixtures/corridor-profiler/synthetic-narrow-gate-route.json` holds the same synthetic occupied-cell map for both planner variants. Baseline route search takes `9.000 m`; applying a `0.35 m` additional footprint margin routes around the narrow gate in `23.925 m` (553 expansions, within the fixture's 40 m leg bound). The current planner already models vehicle footprint and turning radius; this comparison demonstrates a conservative route choice under a stricter margin, not a claim that the route is physically safe. Both variants keep 3D clearance and wheel support UNKNOWN. The deterministic check is `tests/test_offline_navigation_improvement.py`.

## Verification status and next real-run evidence

The offline core suite and viewer/replay tests verify synthetic decision agreement and bounded trace sampling. Both the full mod project and packaged C# 6 script set compile against the local Space Engineers Mod SDK at `/media/alu52/GSSD/SteamLibrary/steamapps/common/SpaceEngineersModSDK/Bin64_Profile`, with 0 warnings and 0 errors. The check used `Sandbox.Game.dll` SHA-256 `29bd826ad29f1b42b0be418df54b1da64cdd06f40e44750405b7dc86f28db7f8` and `VRage.Game.dll` SHA-256 `b8029c54e6962688e9c6af7317e19c6e3f99a1c647f9ae5ba36a1eaf1fbd96ec`. The script check used an isolated temporary package copy; it did not refresh the normal package directory. A second staged-script compile with generated revision/hash metadata also passed. This is compile-time evidence only, not an in-game load or runtime test. No live service or vehicle was touched. The next real-run check is to verify that a loaded, built package emits the same provenance strings stamped in its source. Until then, real Red Truck width, margins, 3D clearance, wheel support, and exact historical failure location remain unverified.
