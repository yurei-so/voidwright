# Offline navigation regression runner

Run the archived Blue planner/follower scenarios and write comparable JSON and Markdown reports:

```bash
./scripts/run-navigation-regressions.sh
```

Pass a different v1 scenario manifest and output directory as the first and second arguments. The runner executes Voidwright's existing `LandKinematicPlanner` and `LandRouteFollower` Core source in a deterministic raster/kinematic model. It does not start or contact a game server.

## Current coverage

`scenarios/navigation-regression/v1/blue-height-sensitivity.json` binds two separate archived geometry inputs:

- The original 703-wall Blue map, with the historically observed offline planner `NoPath` result as the expected failing navigation case.
- The one-block-removed 702-wall counterfactual, with the offline planner/follower arrival as the expected successful case.

Both have the same recorded start and destination. The original map and counterfactual remain separate geometry files and are hash-bound in the output. The report includes planner result, arrival, simulated seconds, arrival error, planner and driven path lengths, minimum raster clearance, reverse distance/sample count, steering saturation/sample count, expansion count, and the exact Core source and scenario hashes. Metrics that cannot be produced for a `NoPath` case are `null` and render as `n/a`.

The runner compares its present offline result to explicit expected planner/arrival outcomes; it does not reconstruct the historical Red, Yellow, Green, or live Blue vehicle telemetry. Those archived CSVs and summaries have incompatible schemas, starts, and evidence quality, and only the Blue planner replay currently has a complete map geometry input. Red/Yellow/Green live traces are not silently presented as controller replays. This workflow can accept further v1 scenario entries when a complete offline map/route fixture and provenance are available.

## Scenario format

The manifest schema is `voidwright.navigation-regression.v1`. It names the exact start/destination, geometry evidence bindings, obstacle representation, vehicle footprint and motion bounds, planner limits, controller tuning, expected outcomes, and evidence links. The runner derives follower limits with the same `LandRouteFollowerTuningPolicy` used by the runtime code, so changes to `lookaheadTurningRadiusFraction` and `lookaheadSeconds` affect the replay. Geometry assets retain their own schema and hashes. The runner rejects unsupported schemas, a start/destination that disagrees with its bound geometry, missing inputs, or inconsistent clearance settings.

Outputs are `report.json` (`voidwright.navigation-regression-report.v1`) and `summary.md`. Reports omit wall-clock generation timestamps so identical source, manifest, and geometry inputs produce byte-stable results. Exit status is 0 when every case matches expectation, 1 on an expectation regression, and 2 for invalid input or execution errors.

## Verification

```bash
python3 -m unittest discover -s tools/NavigationRegression -p 'test_*.py' -v
```

The result is offline evidence only. The occupancy raster is a reconstruction of archived point-hit geometry, and the follower is a deterministic kinematic approximation; neither models the Space Engineers collision mesh, suspension, traction, perception timing, live brakes, or stopping receipts. In particular, the one-block result explains only the archived offline planner difference and does not establish why any live Blue run failed.
