# Smooth Operator obstacle-course scoreboard

## Matched development campaign

Both runs use `scenarios/obstacle-course/v1/campaign.json` (SHA-256 `ad765d9fd5187b7cdfa5e5d7aad7abb3a790810b769da8c9ef7d0b077e864c1d`), the same 13 scenario IDs, geometry, vehicle model, controller settings, timestep, and 90-second simulation cap. The runner invokes `LandNavigationController.PlanWorldDestinationKinematicFromPose` and `LandNavigationController.Update`, then integrates a deterministic kinematic vehicle model.

| Measure | Baseline | Selected candidate |
|---|---:|---:|
| Expected planner outcomes matched | 9/13 | 13/13 |
| Campaign objectives passed | 8/13 | 12/13 |
| Synthetic goal arrivals with settled stop | 7/11 | 10/11 |
| Archived Blue counterfactual arrival | yes | yes |
| Collision events | 0 | 0 |
| Arrivals inside 3.1 m acceptance radius | 8 | 11 |

Baseline source revision: `b62794ca7cfe82044e94590700ecb4668eb583bb`; Core SHA-256 `206b6a957050ba7c715b0ecd63b4fd0a71221cf9dcec3313dfd6d60b0c3791e1`.

Candidate source revision: `deedb7b82613618c6cbd15673f94448416a574bf`; Core SHA-256 `5e228692951dca59a3e0ff46806862a31ab4addaa62629e6b8ff077130d2a2e7`.

## Failure analysis and selected change

The baseline follower treated the final safe-path endpoint as though it were the requested world destination. If the path ended short of the destination, its full arrival radius could report `Arrived` while the vehicle remained outside the GPS tolerance. The candidate records the endpoint offset and reduces the follower's terminal radius by that offset. Exact endpoints retain the configured radius. This is an endpoint-accuracy correction, not a speed or clearance relaxation.

Four synthetic scenarios that stopped outside the target radius now arrive and settle inside it: gentle curves (5.26 m to 3.00 m), offset obstacles (3.66 m to 2.91 m), S-curve (3.19 m to 2.96 m), and obstacle-near-destination (3.17 m to 2.00 m). Their arrival times rose by roughly 0.3–5.4 seconds as the controller completed the approach. Tracking-error recovery remains under 60 seconds at 54.68 seconds.

One objective still fails: the newly revealed dead-end arrives and settles at 0.85 m error, with no collision, but takes 74.20 seconds against the 60-second target. This remains visible as a failure. The baseline has 71.05 seconds on that same case. The lookahead-only 1.35R trial did not improve the development score (8/13) and is preserved separately under `runs/lookahead-1.35/`; it was rejected.

The original Blue map remains an expected `NoPath`; the one-block-removed map is a separate counterfactual and arrives in 28.33 seconds. Its initial heading of 0 radians is an assumption, not measured telemetry, and the counterfactual does not establish the cause of the earlier live failure.

## Held-out generalization set

Five cases were generated from the existing VRageCage SplitMix64 `held-out` split with master seed `26001025`. Their original generator files, per-case seeds, and hashes are retained under `holdout-source/`; converted Voidwright geometry and a fixed manifest are under `holdout-26001025.json` and `assets/holdout/`. The conversion rotates the micro-world axis into the Voidwright +Z travel direction, scales positions and obstacle radii by 5, then rasterizes discs conservatively onto the 2 m grid. The geometry is synthetic and was fixed before candidate evaluation.

The selected candidate passed 5/5 held-out planner and arrival objectives. The seeds are `5471485823048656324`, `3317122887062854310`, `4391841390214782540`, `1862053798325230788`, and `3580816651242185315`. This is a small initial check, not broad proof of generalization. Keep this set held out; promote any future failure into a separate development scenario.

## Reproduction

From this Voidwright checkout:

```bash
./scripts/run-navigation-regressions.sh scenarios/obstacle-course/v1/campaign.json artifacts/obstacle-course/current
./scripts/run-navigation-regressions.sh scenarios/obstacle-course/v1/holdout-26001025.json artifacts/obstacle-course/holdout-current
python3 -m unittest discover -s tools/NavigationRegression -p 'test_*.py' -v
dotnet build tools/NavigationRegression/NavigationRegression.csproj -c Release
```

The runner writes `report.json`, `summary.md`, and per-scenario telemetry CSVs. A campaign with a failing objective exits 1 after preserving its outputs. Saved matched reports and telemetry are in `runs/baseline/`, `runs/candidate/`, and `runs/holdout/`.

## Measurement limits

All new course scenarios and the converted holdout are synthetic. Blue inputs are archived planar geometry. The simulator is a deterministic kinematic approximation, not Space Engineers physics or live vehicle telemetry. Minimum clearance and collisions are sampled at the vehicle center against raster cells; they do not prove swept-chassis clearance. Tracking error is distance from the raster route polyline and is a proxy for the controller's private smoothed path. Steering saturation and reverse are measured from issued offline controller commands. The reports leave metrics null when planning returns `NoPath`.

No live server or worker was started, queried, staged, stopped, or modified for this goal.
