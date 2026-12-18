# Offline navigation regression

Manifest: `scenarios/obstacle-course/v1/holdout-26001025.json`  
Manifest SHA-256: `029711790588eaa93a546a0fa6971757a7f575e7e1f468dd5a86e661462ff4d8`  
Planner/controller Core SHA-256: `5e228692951dca59a3e0ff46806862a31ab4addaa62629e6b8ff077130d2a2e7`

Source revision: `deedb7b82613618c6cbd15673f94448416a574bf`  
Control path: `LandNavigationController.PlanWorldDestinationKinematicFromPose + LandNavigationController.Update`  
Simulation model: Voidwright Core navigation controller with deterministic kinematic vehicle integration at the manifest timestep.  
Controller configuration: `{"lookaheadTurningRadiusFraction":1.15,"lookaheadSeconds":1.8,"lateralAccelerationMetersPerSecondSquared":1.0,"timeStepSeconds":0.016666666666666666,"maximumSimulationSeconds":90.0,"arrivalRadiusMeters":3.1,"steeringSaturationThreshold":0.95,"maximumAccelerationMetersPerSecondSquared":0.5,"maximumBrakingMetersPerSecondSquared":0.8,"targetArrivalSeconds":60.0,"coastDecelerationMetersPerSecondSquared":0.05}`

| Scenario | Expected planner | Result | Arrival | Time (s) | Error (m) | Path (m) | Min clearance (m) | Reverse samples / m | Steering saturation | Route-end gap / stop / collision / tracking / steering / replans |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---|
| Seeded held-out micro-world held-out-4bee9f5dec66a5c4-0000 | Found | Found (PASS) | yes | 38.20 | 2.56 | 103.70 | 6.00 | 0 / 0.00 m | 0/2292 | 2.00 m / yes / 0 / 2.21m / 2 / 0 |
| Seeded held-out micro-world held-out-2e08c9b0dfb31aa6-0001 | Found | Found (PASS) | yes | 42.37 | 2.36 | 122.08 | 6.00 | 0 / 0.00 m | 281/2542 | 0.00 m / yes / 0 / 5.26m / 1 / 0 |
| Seeded held-out micro-world held-out-3cf2f479b59c1e4c-0002 | Found | Found (PASS) | yes | 34.50 | 2.97 | 97.03 | 6.00 | 0 / 0.00 m | 0/2070 | 0.00 m / yes / 0 / 0.00m / 0 / 0 |
| Seeded held-out micro-world held-out-19d7581061d79cc4-0003 | Found | Found (PASS) | yes | 34.50 | 2.97 | 97.03 | 6.00 | 0 / 0.00 m | 0/2070 | 0.00 m / yes / 0 / 0.00m / 0 / 0 |
| Seeded held-out micro-world held-out-31b19dc5b7182263-0004 | Found | Found (PASS) | yes | 41.90 | 2.99 | 105.77 | 4.00 | 0 / 0.00 m | 0/2514 | 2.00 m / yes / 0 / 2.48m / 1 / 0 |

`n/a` means the metric was not produced by that scenario. Tracking error is maximum distance to the current raster route polyline, a proxy for the controller's private smoothed path. Clearance and collision use the cell occupancy model at the simulated center point; they do not prove swept-chassis clearance. This remains an offline deterministic kinematic replay, not Space Engineers physics or live vehicle evidence.
