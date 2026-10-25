# Offline navigation regression

Manifest: `scenarios/obstacle-course/v1/campaign.json`  
Manifest SHA-256: `ad765d9fd5187b7cdfa5e5d7aad7abb3a790810b769da8c9ef7d0b077e864c1d`  
Planner/controller Core SHA-256: `5e228692951dca59a3e0ff46806862a31ab4addaa62629e6b8ff077130d2a2e7`

Source revision: `deedb7b82613618c6cbd15673f94448416a574bf`  
Control path: `LandNavigationController.PlanWorldDestinationKinematicFromPose + LandNavigationController.Update`  
Simulation model: Voidwright Core navigation controller with deterministic kinematic vehicle integration at the manifest timestep.  
Controller configuration: `{"lookaheadTurningRadiusFraction":1.15,"lookaheadSeconds":1.8,"lateralAccelerationMetersPerSecondSquared":1.0,"timeStepSeconds":0.016666666666666666,"maximumSimulationSeconds":90.0,"arrivalRadiusMeters":3.1,"steeringSaturationThreshold":0.95,"maximumAccelerationMetersPerSecondSquared":0.5,"maximumBrakingMetersPerSecondSquared":0.8,"targetArrivalSeconds":60.0,"coastDecelerationMetersPerSecondSquared":0.05}`

| Scenario | Expected planner | Result | Arrival | Time (s) | Error (m) | Path (m) | Min clearance (m) | Reverse samples / m | Steering saturation | Route-end gap / stop / collision / tracking / steering / replans |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---|
| Straight-line travel and final stop | Found | Found (PASS) | yes | 40.22 | 2.97 | 117.03 | n/a | 0 / 0.00 m | 0/2413 | 0.00 m / yes / 0 / 0.00m / 0 / 0 |
| Gentle curved corridor | Found | Found (PASS) | yes | 47.27 | 3.00 | 125.15 | 8.00 | 0 / 0.00 m | 0/2836 | 2.00 m / yes / 0 / 2.64m / 1 / 0 |
| Tight-turn bypass around a central island | Found | Found (PASS) | yes | 44.78 | 2.99 | 132.84 | 6.00 | 0 / 0.00 m | 0/2687 | 0.00 m / yes / 0 / 2.26m / 1 / 0 |
| Narrow corridor | Found | Found (PASS) | yes | 40.22 | 2.97 | 117.03 | 12.00 | 0 / 0.00 m | 0/2413 | 0.00 m / yes / 0 / 0.00m / 0 / 0 |
| Lateral avoidance around offset obstacles | Found | Found (PASS) | yes | 50.73 | 2.91 | 151.05 | 6.00 | 0 / 0.00 m | 281/3044 | 0.00 m / yes / 0 / 5.26m / 2 / 0 |
| Alternating S-curve openings | Found | Found (PASS) | yes | 41.83 | 2.96 | 121.82 | 6.00 | 0 / 0.00 m | 0/2510 | 0.00 m / yes / 0 / 2.88m / 2 / 0 |
| Newly observed dead-end barrier and replan | Found | Found (FAIL) | yes | 74.20 | 0.85 | 226.59 | 6.00 | 0 / 0.00 m | 93/4452 | 0.00 m / yes / 0 / 3.85m / 1 / 1 |
| Obstacle beside the destination approach | Found | Found (PASS) | yes | 49.77 | 2.00 | 144.80 | 6.00 | 0 / 0.00 m | 0/2986 | 2.00 m / yes / 0 / 1.98m / 1 / 0 |
| Constrained final corridor | Found | Found (PASS) | yes | 40.22 | 2.97 | 117.03 | 16.00 | 0 / 0.00 m | 0/2413 | 0.00 m / yes / 0 / 0.00m / 0 / 0 |
| Clearance-sensitive 20 m passage | Found | Found (PASS) | yes | 40.22 | 2.97 | 117.03 | 10.00 | 0 / 0.00 m | 0/2413 | 0.00 m / yes / 0 / 0.00m / 0 / 0 |
| Injected lateral error followed by explicit replan | Found | Found (PASS) | yes | 54.68 | 2.78 | 138.20 | 4.00 | 0 / 0.00 m | 0/3281 | 2.00 m / yes / 0 / 3.60m / 1 / 1 |
| Archived Blue original 703-wall map | NoPath | NoPath (PASS) | no | n/a | n/a | n/a | n/a | n/a / n/a m | n/a/n/a | n/a m / n/a / n/a / n/am / n/a / n/a |
| Archived Blue one-block-removed counterfactual | Found | Found (PASS) | yes | 28.33 | 2.96 | 75.40 | 8.00 | 1700 / 75.40 m | 0/1700 | 0.55 m / yes / 0 / 13.66m / 0 / 0 |

`n/a` means the metric was not produced by that scenario. Tracking error is maximum distance to the current raster route polyline, a proxy for the controller's private smoothed path. Clearance and collision use the cell occupancy model at the simulated center point; they do not prove swept-chassis clearance. This remains an offline deterministic kinematic replay, not Space Engineers physics or live vehicle evidence.
