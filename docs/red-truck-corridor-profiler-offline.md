# Red Truck corridor profiler: offline evidence path

## What each record means

`land-route-search-input` records capture the exact planar input passed to `LandHybridRoutePlanner`: map basis and bounds, the measured support-plane reference, vehicle half-width/length and minimum turning radius, start/goal/heading, planner limits, motion contract, and a hash of the planner's occupied cells. One bounded cell snapshot is emitted per static map and later search inputs reference it by `mapSnapshotId`.

The cell set is planner belief derived from static support-grid blocks above the measured support plane. Empty cells are not proof of free space. These records do not establish 3D swept clearance, wheel support, or traversal permission. Evaluator-owned `VehicleClearanceDecisionTrace` records remain the source for per-segment width lower bounds and collision decisions.

`land-global-route` and `land-forward-opportunity-result` link their result to `inputId`. The first planner collision rejection reports its sampled pose and, when an occupied cell caused it, the exact planner cell coordinate. It is a diagnostic of a rejected primitive, not proof that this cell alone explains a no-route result.

## Offline replay

Build the bounded replay tool from this checkout and replay a captured complete trace:

```sh
dotnet run --project tools/RoutePlannerOffline/RoutePlannerOffline.csproj -- \
  --search-input path/to/game.log RUN:input:N output.json
python3 tools/route_search_trace_viewer.py path/to/game.log RUN:input:N output.html
```

The replayer verifies the cell count and SHA-256 before running the current checkout's planner against those exact inputs. `replayMatches` requires recorded status/reason, path length (within 0.00001 m), and expanded-state count to match; source-build drift can make a mismatch meaningful. It refuses an incomplete or hash-mismatched map. The viewer renders the logged cells, route poses, modeled vehicle footprint, and first planner-rejected cell; it performs no collision or clearance computation. Its width strip reports the required vehicle width and keeps available width, 3D clearance, and ground support explicitly UNKNOWN.

## Archived Red Truck limitation

The archived Red run can be overlaid with its last route sketch and sampled positions, but it contains no evaluator-owned width or margin measurements, no complete planner obstacle-cell snapshot, and no linked route-search input from the new schema. Its current width profile is therefore UNKNOWN. The receipt's claimed log hash also differs from the archived copy's hash, so the archive cannot be treated as the exact receipt artifact. The replay under `artifacts/corridor-profiler-20261113/archived-red-route.html` is a route/execution overlay only.

## Synthetic example

`tests/fixtures/corridor-profiler/synthetic-planner-search.log` exercises a finite-radius route around a synthetic seven-cell barrier. Its vehicle dimensions and obstacle map belong only to that fixture. The rendered example under `artifacts/corridor-profiler-20261113/synthetic-planner-search.html` demonstrates the viewer and first-rejection marker; it is not Red Truck evidence.

On the checked-in fixture, exact replay currently matches the recorded status/reason, 13.947 m route length, and 183 expanded states. The planner took a detour around the barrier after rejecting 105 motion primitives; the first sampled rejected primitive intersects planner cell `(0, 0)`. This shows what the trace can explain about the planner's 2D belief, while the viewer correctly leaves physical clearance and support UNKNOWN.
