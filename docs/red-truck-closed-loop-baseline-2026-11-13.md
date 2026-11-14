# Red Truck closed-loop baseline

**Audit date:** 2026-11-13 (America/Chicago)
**Mode:** read-only source, archive, and process inspection; no vehicle commands.
**Source baseline:** local `dev` at `b7f6809` when this audit began.

## Current state

- The tracked worktree was clean at audit start. Pre-existing untracked
  directories `.build/`, `tests/Voidwright.CoreTests/.build/`,
  `tools/ModScriptCompileCheck/.build/`, `tools/PluginCompileCheck/.build/`,
  `tools/__pycache__/`, and `voidwright/` were preserved.
- The configured read-only Voidwright snapshot reports `exists=false`,
  `readable=false`, and `fresh=false` because its configured snapshot file is
  absent.
- A read-only process check on mpai found one active Magnetar instance,
  `land-nav-v4r1-blue-20261023-p`; no Red Truck server was active. The
  historical Red instance directory `land-nav-smooth-20261024-k` exists, but
  this audit did not start or change it.
- After approval for a stationary read-only start, an exact `vragecage status`
  and `instances` recheck found `land-nav-smooth-20261024-k` inactive with no
  bound server process. Its active-run record still contains a
  `destructive-lab` `drive-to-coordinate-depth` command for the Blue zone
  (run `cba83f942a682bef1c199a8b9c87f340`, operation
  `286ca807103693284f1734261b754e25`, max speed 3.5 m/s). The deployed worker
  launch code passes that persisted command and target into the game process.
  I therefore did not start it: this is not a safe stationary observation
  target, and the authorization does not permit clearing or replacing its
  stored command. Its latest receipt is `passed=false`, operation `timeout`,
  `clean_shutdown=true`, with one fixture edit recorded. A fresh already-
  running Red session or a separate clean read-only snapshot is still needed.
- The workstation `vragecage` client and the worker's deployed
  `/home/alu52/.local/share/vragecage-worker/vragecage` differ by SHA-256
  (`d84b4bcce537be2f0a39a534517a9b7e6dcdae851d10fa4624d9a1cf6ee3ea74`
  versus
  `9f15d14cf7a34283dbeac048a253bb53abe2468cc285334dce499fce8ad32548`).
  Startup behavior was checked in the deployed worker copy, not inferred from
  the local client.
- A separate prepared clone, `land-nav-smooth-20261024-j`, passed the safe
  start review: exact Codex Truck/controller/camera and Red Zone GPS in the
  saved fixture; `discovery-only`; no active or pending command; previous
  receipt and current runtime both said control adapters were inactive. Under
  the stationary-observation approval, it started as run
  `057e47b174b8e9baf3fddd096917b66a`. Game readiness passed, the read-only
  marker appeared, and no lab operation event or movement command was present.
  Its fresh snapshot at simulation tick 2500 contains zero Agent Cores/agents
  and zero connected humans. Thus it yielded no live truck pose, geometry,
  planner decision, or evaluator trace; stationarity itself was not verifiable.
  The staged mod tree was
  `f122fe556140ece60e98694884786d3ea9a4e75671fb980aed9c1840b754ef1a`, so
  this runtime is not proven to match the latest `dev` source. The clone was stopped cleanly,
  with `clean_shutdown=true` and `fixture_edit_count=0`; it is now inactive.
  Captured files and checksums are in
  `artifacts/red-read-only-observation-20261113/land-nav-smooth-20261024-j/`.
- There is no fresh, live Red pose, orientation, envelope, planner map, or
  evaluator trace available from the current runtime. Fresh Red observation is
  blocked on a current, enrolled Red session or an operator-provided
  read-only snapshot. The stopped legacy clone cannot produce the required
  live records without a new, separately authorized clean read-only build.

## Source and integration points

The current closed-loop source path is:

1. `WorldDataTripwireProducer` obtains same-grid discovery and bounded
   world-data observations, builds the static planner map, records exact
   `land-route-search-input` snapshots, and invokes `LandHybridRoutePlanner`.
2. Planner outputs include `inputId`/`planId`, route status, cost, direction
   changes, rejection counters, and bounded `land-global-route-pose` records.
3. Candidate motion is evaluated by `VehicleAwareClearancePolicy`; its trace
   contains the evaluator's vehicle envelope, swept station bounds,
   obstacle/free-volume evidence, width lower bounds, support status, and
   freshness/safety-gate inputs. `clearance_trace_viewer.py` renders these
   fields without recomputing collision results.
4. `MovementPreflight` and `MovementCommandGate` require fresh run-,
   operation-, fixture-, grid-, controller-, sensor-, and brake-bound evidence
   before dispatch. Unknown or failed gates stop dispatch. The game adapter
   reports wheel steering/propulsion, brake, handbrake, and owned stop state.

`LandRoute3DValidationPolicy` can aggregate exact segment sweeps, but its
production caller is not wired to the global route-plan record. The live path
does issue evaluator checks for local candidates before actuation, while the
archive has no shared planner-input/evaluator-decision IDs. This is an
integration gap for full-route planner/evaluator agreement, not a reason to
weaken local clearance gates.

Relevant implementation: `Data/Scripts/Voidwright/Core/LandHybridRoutePlanner.cs`,
`LandRouteSearchInputTrace.cs`, `LandRoute3DValidationPolicy.cs`,
`VehicleAwareClearancePolicy.cs`, `Data/Scripts/Voidwright/Game/WorldDataTripwireProducer.cs`,
`VoidwrightLabPreflight.cs`, and `tools/clearance_trace_viewer.py`.

## Receipt-bound archived Red behavior

The `red-route-revalidated` receipt names operation
`28e334db714b6837e935066cf156e8f2`, run
`227f558c473cb61bedf825c083bf38df`, and staged mod tree
`df3a8c1a226d9c7f1d04c63ba4b40902b632ce50653bdebaa193577a8a01e200`.

The checked-in `game.log` copy is 1,138,730 bytes with SHA-256
`d39358170a585c913d5b3f2b1beac54be29531eaa04f249b6bee04972af65dda`. It
does not match the receipt's 1,133,503 bytes and digest
`5a7200e5a54de242fc2471cc622a90e9ccefd7edfd4af329e828e226433e827d`. The
receipt's original mpai log path now points to a 1,139,946-byte file with
digest `4e9f56d1887e289bb3987a1f56cd48228540135e05d0f6189a50f83828999c3b`.
Its first 1,133,503 bytes match the receipt digest exactly. That prefix is
preserved as
`artifacts/smooth-operator-20261024-followup/red-route-revalidated/game.log.receipt-prefix-1133503`;
the provenance sidecar is `archive-provenance-receipt-prefix.json`. Neither
older source copy was overwritten. Receipt-exact route and failure views are
under `artifacts/corridor-profiler-20261113/archived-red-receipt-exact/`.

The exact prefix and receipt-bound summary agree on byte count and hash. The
operation contains 145 guided samples: 13 `route=nopath` /
`routeValidation=input-invalid` records at ticks 28–268, then 132 `found` /
`valid` route records. All 13 invalid records report 63–64 surface hits from
64 terrain probes and 1,662–7,939 footprint rejects for unknown surface
height. Twelve of the 13 report zero obstacle cells. The log lists only eight
height samples per event; they are unresolved samples, not obstacle bounds.

The receipt reports `passed=true`, operation `complete`, and a terminal
`arrival_radius_reached` at 4.951 m from target and 0.05 m/s after 48.35 s.
Its summary reports 108.227 m of path, 47.584 m displacement, 70/145 samples
at steering saturation (48.3%), 47 reverse samples, 21 brake samples, and 11
brake transitions. The receipt also says `clean_shutdown=false`. A longer
post-receipt copy contains a preflight-deadline timeout at tick 3540; that
event is outside the receipt-sized prefix and is recorded separately.

This is one actual archived run with a reported terminal arrival, not a
repeated-run reliability result. It had no evaluator decision trace, complete
planner occupancy snapshot, physical envelope, evaluator-owned swept profile,
or route-bound wheel-support measurements. `collisionContact` is recorded as
unavailable through the historical mod API. The staged mod tree hash is
present, but the exact source revision is not.

## Vehicle, observation, and control evidence

| Item | Verified evidence | Unknown or limitation |
| --- | --- | --- |
| Planner footprint | Historical Red telemetry records `vehicleHalfCells=1,1`. | Those are planner cells, not measured physical width/length or tire footprint. The archived run has no complete planner cell snapshot. |
| Turning inputs | Historical log records wheelbase 3 m, max steering angle 0.262 rad, and minimum turn radius 11.196 m. | No same-run physical wheel/tire/suspension envelope is recorded. The values are controller-reported, not independently calibrated in this archive. |
| Sensor scan | 37/37 ranges are reported on the operation's scan records; the current source defines a 37-entry, 10-degree bearing sequence. | Exact historical source revision and camera pose are not bound, so archived range order is not transformed into world-space obstacle geometry. |
| Terrain | 64 probe events usually hit static-grid surfaces; logged missing-height samples say `heightKnown=0`, `heightSource=none`. | No validated terrain-height reconstruction, continuous wheel support, or contact-patch coverage exists. |
| Obstacles | The planner reports no obstacle cells in 12/13 early invalid-route records. | This is not proof of a physically clear corridor. Ray ranges have no recorded obstacle volume or evaluator identity. |
| Actuation | Historical records show `Voidwright.Game` wheel overrides and steering/drive/brake/handbrake values. The receipt reports one arrival. | No synchronized evaluator trace or verified collision-contact telemetry is paired to those commands. Steering saturation is frequent, but the archive does not establish that it caused the early planner rejection. |

## “Corridor not clear” cause assessment

| Candidate cause | Assessment from available evidence |
| --- | --- |
| A. Incorrect occupancy map | **Unknown.** The replay confirms 0 planner obstacle cells in 12/13 early invalid-route records and 27 in 1/13, with no full hash-verified cell snapshot. Zero or partial obstacle cells are not a free-space proof. |
| B. Missing/stale observations | **Observed contributor.** Across all 13 invalid-route records, footprint rejection counts include 1,662–7,939 unknown-height samples; each event has 64 terrain casts with 63–64 surface hits, and every record reports `goalKnown=False`. The 37/37 sensor-range set is valid but has no verified historical world transform or freshness age. The unavailable historical source prevents isolating which invalid input check was decisive. |
| C. Overly conservative envelope | **Unknown.** The 1×1 planner-cell half footprint has no linked physical envelope. |
| D. Turning constraints | **Observed downstream stress, not established as the early rejection cause.** 48.3% of guided samples are at steering saturation; early `input-invalid` records occur before valid guidance. |
| E. Coordinate/geometry error | **Unknown.** The run logs local and world positions, but no verified transform links planner-local axes, historical camera bearings, and evaluator frame. |
| F. Missing wheel support | **Unmeasured.** No route-bound continuous support record exists. |
| G. Planner/evaluator disagreement | **Untestable historically.** The exact run has no evaluator trace and no shared route-input/decision binding. |
| H. Movement-interface limitation | **Not demonstrated as the early failure cause.** Wheel overrides were used, and one receipt-reported arrival occurred; this does not prove reliability or precise tracking. |
| I. Genuine obstruction | **Unknown.** No authoritative swept collision or obstacle geometry is present. |

## Offline behavior and current metrics

- The deterministic evaluator fixture matrix produces traversable, narrow,
  blocked, stale-geometry, and unknown-support decisions from
  `VehicleAwareClearancePolicy`; the HTML viewer uses the same serialized
  classifications and recorded geometry.
- The synthetic planner comparison holds the map fixed: baseline path 9.000 m;
  an additional 0.35 m footprint margin routes around a narrow gate in 23.925 m
  with 553 expansions, within the 40 m fixture bound. It tests a wider-route
  policy; it does not address the archived unknown-height root cause or prove
  physical safety.
- Current verification: core suite 186/186; 19 focused viewer, route replay,
  archived-failure, and navigation-comparison tests passed; seven evaluator
  fixtures regenerated identically from the current evaluator. Prior full mod
  and packaged C# 6 builds passed with 0 warnings/errors. No game was launched
  and no vehicle moved in this baseline task.

### 2026-11-14 offline follow-up

- Added per-segment Euclidean distance from the route centerline to the nearest
  uncertainty-expanded obstacle box, plus residual clearance after subtracting
  the evaluator's effective bounding-sphere radius. Oriented obstacle
  projections retain their local orthonormal frame. Invalid inventory geometry
  leaves the measurement UNKNOWN.
- The synthetic barrier replay now passes the planner detour under exact
  segment-to-box distance versus the same enclosing sphere radius. Its
  formerly rejected segment has +0.235912 m residual clearance; the minimum
  along the complete synthetic route is +0.155677 m. The control route that
  omits the obstacle remains BLOCKED against its actual box. This corrects an
  AABB-expanded-sphere corner overestimate while retaining the conservative
  bounding-sphere envelope. These are synthetic measurements only, not Red
  geometry.
- Verification: Core suite 191/191; mod build succeeded with zero warnings or
  errors; packaged C# 6 compile check succeeded with zero warnings or errors.
  Local package SHA-256: `3b856eee2ae6bfc05aa38d9c8408dd204956d6de73422f19f54905675ac0ff4`.
  The package was not staged or loaded, and no game was launched.
- The clearance viewer now displays both recorded centerline distance and
  residual envelope margin per evaluator station, showing absent or non-finite
  measurements as UNKNOWN and performing no collision math. Evaluator JSON
  fixtures were regenerated from the current core policy. Python suite:
  89/89; focused clearance-viewer suite: 16/16.

## Evidence ladder and authorization

| Level | Status |
| --- | --- |
| 1. Deterministic offline fixtures | **Complete.** Numerical synthetic evaluator margins and planner outputs are rendered and regression-tested. |
| 2. Archived Red replay | **Receipt-exact replay complete with explicit boundaries.** It shows the 13 unknown-height route failures and one receipt-reported later arrival; no archived evaluator clearance profile exists. |
| 3. Fresh real-vehicle observation | **Partial, disposable clone only.** Clone `land-red-observe-20261113-d` produced two Agent Core snapshots 60 seconds apart with matching pose/orientation and zero reported linear velocity on five physical grids. It produced no planner/evaluator receipt, vehicle-envelope verification, swept clearance, or wheel-support proof. This is not a measurement of the target live Red instance; its configured read-only snapshot remains absent. |
| 4. Controlled vehicle validation | **Plan prepared; execution not authorized.** Requires a separate explicit approval after fresh, same-run stationary geometry and evaluator evidence. |
| 5. Iterative real navigation improvement | **Not demonstrated.** Current measured improvement is synthetic only. |

### Proposed controlled validation plan (not approved for execution)

#### Readiness audit (2026-11-14)

This is a plan outline, not an executable movement authorization. The only
fresh Red observation instance is disposable clone
`land-red-observe-20261114-k`, staged from the development tree recorded below
and cleanly stopped after command-free discovery. That run did not emit a
planner route or evaluator profile and did not verify the physical vehicle
envelope, tire dimensions, swept clearance, or wheel support. Its saved-state
and staged-package hashes identify the observation receipt, not a currently
loaded runtime. Do not restart it or infer fresh identity from that receipt.

The movement bounds below are proposed only for a future, separately approved
test. Before that approval can be actionable, a fresh authorized Red runtime
must establish exact instance/run/grid/controller/camera/wheel identity, and a
same-run stationary capture must provide the full geometry, route, evaluator,
support, preflight, and stop evidence listed below. An operator must be named
for continuous supervision, with the independent stop path bound to that run
and demonstrated available before dispatch. These items are currently
unverified; if any is absent, the result is **NO-GO** and no movement is sent.

- **Target:** the exact Red grid/controller/camera and four wheel bindings must
  be freshly rediscovered in the disposable Red environment. The historical
  candidate is `land-nav-smooth-20261024-k`, controller `109757373872418233`,
  camera `74011513536052165`; if current identity differs or the instance is
  protected, stop and re-plan.
- **Pre-movement stage:** use an already available running instance only; no
  service start/restart or deployment. Capture a stationary, same-tick
  discovery, 37-ray scan, full wheel/body envelope, planner map, evaluator
  swept profile, support, and host/mod preflight. Any missing/stale/UNKNOWN
  gate prevents motion.
- **First bounded motion, after separate approval:** one forward-only 2 m leg
  on an evaluator-TRAVERSABLE, support-verified open segment; speed cap
  0.25 m/s; total excursion cap 2.5 m. No reverse, route expansion, or
  configuration change. This is a steering/braking and trajectory-tracking
  check, not a full Red-zone mission.
- **Supervision and stop:** operator watches continuously; verify host brake
  attestation and independent emergency stop before dispatch. Stop on identity
  drift, failed/unknown/stale preflight, missing sensor frame, unknown support,
  clearance below margin, path deviation over 0.25 m, speed over cap, brake
  mismatch, unexpected contact, or telemetry loss. Confirm stationary dwell,
  neutral wheel commands, and applied brake before ending.
- **Telemetry:** exact planner input and map hash; evaluator decision and
  station widths; sensor freshness and coverage; pose/orientation transform;
  planned and executed path samples; steering, wheel overrides, braking,
  path/deviation, minimum clearance/support, stop result, and terminal receipt.
- **Risk and rollback:** unknown geometry, terrain edges, steering saturation,
  actuator ownership changes, and delayed stop. On any stop condition, issue
  the approved owned stop, preserve the world/logs, make no geometry/world
  edits, and do not resume. A separate approval remains required for the
  instance, exact plan, and each movement operation.

### Current blocker and next action

The protected/target Red runtime and its configured read-only snapshot remain
unavailable. The latest disposable clone observation below supports
stationarity at its two sampled times but produced no planner or evaluator
decision, so there is no same-run route to compare against the profiler.
Starting/restarting a service or dispatching movement is outside this
authorization. A new stationary planner/evaluator capture requires an
available authorized runtime and the same no-movement boundary; any controlled
vehicle validation still requires a separate explicit movement plan and
authorization.

## Follow-up: clone-only discovery and current replay verification

After a separate approval for clone-only stationary discovery, a new disposable
clone `land-red-observe-20261113-a` was given an Agent Core and the current
read-only package. The initial package failed Magnetar compilation because
bounded trace code used `ArgumentOutOfRangeException` and framework SHA-256
APIs. Commit `eb0d4f0` replaces those exception types with supported
`ArgumentException` and routes cell hashing through the existing in-mod
`Sha256Digest` implementation. The fix does not change planner classification,
clearance decisions, or movement gates.

The current `dev` checkout verifies at 186/186 core checks, mod build with 0
warnings/errors, and C# 6 package compile with 0 warnings/errors. Nineteen
focused viewer, route replay, archived failure, planner comparison, and
route-search viewer tests pass. Replaying the receipt-sized Red log prefix
through both archived-replay tools reproduced the checked-in failure JSON and
route JSON byte-for-byte (SHA-256 `251f9060f56d1ad2938532f3dff1c760f4b5acd30e32f977132f325c00d81fa1`
and `3a00254a216862768aa072e925c361a9644352e5acbb7bfb0107feba99654225`).
Fresh HTML/JSON outputs are under
`artifacts/corridor-profiler-20261113/reverification-20261113/`.

The clone discovery session loaded successfully with the read-only marker and
`actuator inactive`; its terminal receipt has no command action, operation ID,
or operation events. The mod snapshot and discovery receipt bind the clone
fixture, runner run, session, snapshot run, tick, and fingerprint. Between
snapshot ticks 4000 and 5500, the main-grid origin changed 0.01552 m and
reported linear speed was about 0.05 m/s. Stationarity is therefore not
verified; the cause is unknown. The clone was stopped cleanly and is inactive.
Its snapshot marks the physical envelope unverified and tire collision
dimensions unknown. It contains no planner evaluation or waypoint receipt.
The clone-only run and hashes are recorded in
`artifacts/red-read-only-observation-20261113/land-red-observe-20261113-a/run-76e1d4f32c909cfef0ba70cb96249157/`.

This follow-up does not change the archived Red diagnosis: the historical early
route failures are tied to unknown terrain heights, while complete occupancy,
swept collision geometry, and wheel-support evidence remain unavailable for
that run. Neither archived replay nor the clone discovery establishes a real
Red corridor clearance result or reliable navigation.

## Follow-up: planner rejection pose overlay (2026-11-13)

The offline planner-belief viewer now draws the exact first rejected sampled
pose as a magenta crosshair, even when the rejection is against the route-map
boundary and therefore has no occupied-cell identity. The marker comes from
the planner's recorded local `(x,z,heading)` sample, expands the viewport when
the sample lies outside the configured bounds, and is labeled as a planner
sample rather than observed obstacle geometry. An occupied-cell outline is
still shown only when the planner names a cell. This does not change route
classification or clearance behavior.

The boundary-rejection fixture confirms the pose marker is visible without an
invented obstacle cell; planner viewer, evaluator viewer, archived replay, and
synthetic navigation checks pass 24/24. The receipt-exact archived Red failure
and route JSON replay outputs remain byte-identical to the prior verification
artifacts (SHA-256 `251f9060f56d1ad2938532f3dff1c760f4b5acd30e32f977132f325c00d81fa1`
and `3a00254a216862768aa072e925c361a9644352e5acbb7bfb0107feba99654225`). New
outputs are under
`artifacts/corridor-profiler-20261113/reverification-20261113-current/`.

A current read-only Voidwright snapshot check still reports that the configured
snapshot file is absent; listing Agent Cores consequently fails with that
same missing-snapshot condition. No live Red observation or evaluator receipt
has become available. Real swept clearance, wheel support, and Red reliability
remain unverified.

## Follow-up: planner coordinate transform verification (2026-11-13)

Both planner views now validate the recorded world waypoint against the exact
planner-input basis: `world = mapOrigin + mapAxisX*x + mapAxisZ*z`, with a
0.0001 m numeric tolerance. The basis is checked for unit axes and the
producer's 0.02 maximum axis dot product. The evaluator viewer suppresses the
global world-space route overlay if any waypoint transform, grid binding, or
complete indexed pose sequence fails; it reports transform mismatch separately
from collision and clearance decisions. The planner-local view reports MATCH,
MISMATCH, PARTIAL, or UNKNOWN and keeps its local planner map distinct from
world-space confirmation.

The updated synthetic plan/evaluator artifact reports a MATCH for all 3/3
world poses. Negative tests cover wrong world coordinates, malformed map axes,
and cross-grid route data. The full Python suite passes 81/81. This remains
synthetic evidence; no fresh Red snapshot or evaluator receipt exists, and no
vehicle operation, deployment, or push occurred.

## Follow-up: replay identity and waypoint continuity (2026-11-13)

The planner-belief replay now binds the selected route result to its `inputId`,
run ID, and grid ID, occupancy snapshots to the same run, grid, and map
snapshot, and waypoint samples to the result's run, grid, and plan ID. A complete route requires
unique finite indices from zero through the reported waypoint count. Missing,
duplicate, malformed, or cross-run waypoint samples cannot create a continuous
full-route line or a full-route distance profile; only adjacent captured
indices are joined. This is visualization/replay validation only and does not
change planner decisions.

Regression coverage includes mismatched result runs and grids, foreign-run or
foreign-grid occupancy snapshots and waypoint samples, missing indices, and
duplicate indices. The full Python suite passes 77/77. The read-only Voidwright snapshot endpoint was
checked again and still reports the configured snapshot absent; Agent Core
listing returns the same missing-file condition. No live Red data, service
change, or vehicle operation occurred.

## Follow-up: second clone-only stationary discovery (2026-11-14 UTC)

A second disposable clone, `land-red-observe-20261113-d`, was created under
the separately approved clone-only stationary-observation scope. Its
discovery-only run had `command=null`, no operation ID or operation events,
and an `actuator inactive` marker. Agent Core snapshots at ticks 7300 and
10900 are 60 seconds apart and record identical position and orientation;
reported linear velocity is zero on all five physical grids. This supports a
stationary finding at the two sampled times, without claiming continuous
motion or angular-velocity proof. The clone service was stopped cleanly and
is inactive. No protected instance was changed and no movement command was
issued.

This capture improves pose and runtime provenance but does not include a
planner evaluation, waypoint receipt, clearance result, or wheel-support
proof. The physical envelope remains unverified, tire collision dimensions
remain unknown, and body geometry is only nominal grid-cell geometry. It
therefore does not establish a traversable Red corridor. Exact run bindings,
hashes, terminal state, and preserved snapshots are in
`artifacts/red-read-only-observation-20261113/land-red-observe-20261113-d/run-c68362fff6b87cf6ba1853008d862506/validation-receipt.md`.

The receipt-exact archived failure replay remains the only direct evidence
about the historical `corridor not clear` planner failures: its early
`input-invalid` events report unknown terrain heights and zero obstacle-cell
hits. This identifies an observation/evidence gap in those records; it does
not prove that the corridor was physically clear or explain later vehicle
behavior. The replay now exposes `route=nopath` separately from
`routeValidation=input-invalid`, classifies these records as invalid planner
inputs, and labels physical traversability UNKNOWN. Receipt-exact verification
reproduced all 13 records and preserved every prior parsed field. The added
diagnostic and regression evidence is documented in `docs/corridor-profiler.md`
and under
`artifacts/corridor-profiler-20261113/reverification-20261114-classification/`.
The historical source revision is unavailable, so this replay clarification
does not repair the old terrain-height acquisition path. Keep unknown height
fail-closed; do not substitute neighbor heights or label samples as obstacles
or traversable ground without authoritative terrain data.

## Follow-up: invalid-route classification in archived replay (2026-11-14 UTC)

At that earlier milestone, `dev` was commit `641e435` (following
stationary-observation receipt commit `846f451`). The archived failure replay
keeps logged `route=nopath`
and `routeValidation=input-invalid` distinct, assigns
`failureClass=planner_input_invalid`, and carries
`geometricTraversability=UNKNOWN` into the JSON and event inspector. This does
not change route selection, evaluator behavior, or safety gates. On the
receipt-exact 1,133,503-byte prefix, all 13 events retained a matching receipt
hash and received this classification; every pre-existing parsed field was
unchanged. The full Python suite passed 81/81. The resulting artifact is under
`artifacts/corridor-profiler-20261113/reverification-20261114-classification/`.

## Follow-up: archived input-invalid evidence correlation (2026-11-14 UTC)

The receipt-sized prefix was replayed again from the current checkout. All
13/13 events retain `route=nopath` and `routeValidation=input-invalid`; all
13/13 report `goalKnown=False`, valid ordered sensor ranges `37/37`, and 64
terrain casts with 63–64 surface hits. Unknown-height footprint rejects range
from 1,662 to 7,939. Planner obstacle-cell counts are zero in 12 records and
27 in one; no event has a complete, hash-bound occupancy snapshot. These
co-occurring deficiencies show that the planner did not establish a physically
blocked corridor. They do not identify whether target validity, height
coverage, occupancy, or another historical input gate was decisive; the exact
source revision and verified camera transform are unavailable.

The offline navigation result remains the previously measured synthetic
narrow-gate case: baseline path 9.000 m versus the margin-aware 23.925 m detour
with 553 expansions. That demonstrates a route-policy tradeoff on its fixture,
not a correction to the historical unknown-height failure or measured Red
vehicle improvement. The archived producer source revision is unavailable;
the present dev tree cannot prove what historical height-query implementation
ran. The current game path already has `MyAPIGateway.Physics.CastRay`, but
`GroundClearanceObservationProducer` uses it only for bounded underbody
samples; it does not produce route-corridor height coverage. Next engineering
step is to test a route-footprint query that retains exact hit position, normal,
surface identity, run/grid binding, gravity basis, and observation tick, while
keeping UNKNOWN and rejecting routes when required samples are missing or
incomplete. Fresh stationary
planner/evaluator evidence still requires an available authorized runtime; no
vehicle movement, service restart, deployment, or push is authorized.

## Follow-up: planner-input terrain boundary (2026-11-14 UTC)

The current `land-route-search-input` header now explicitly carries
`routeTerrainEvidenceStatus=UNKNOWN` and a reason stating that its 2D obstacle
cells contain no route-bound height or wheel-support samples. The planner-belief
viewer renders the status alongside the map and defaults older records to
UNKNOWN. Regression checks pass: core 186/186, route viewer 17/17, full Python
suite 82/82. The packaged game C# 6 compile was not run because
`SPACE_ENGINEERS_BIN64` is unset. This is a diagnostic contract change only,
with no route-selection or safety-gate change. The trace prevents the
visualized 2D planner proposal from being mistaken for terrain coverage. It
does not yet acquire route-surface samples or reduce unknowns; the next step
remains the bounded, exact-run route footprint observation path described
above.

## Follow-up: planner-to-evaluator candidate alignment (2026-11-14 UTC)

Current evaluator receipts now compare their first candidate-path segment with
the next waypoint of the linked same-run global planner route. The record
includes exact next-waypoint index and world position, planar heading delta,
ALIGNED/DIVERGENT/UNKNOWN status, and the reason. The comparison is emitted
only with matching run, grid, controller, planner input, map snapshot,
gravity-up, and candidate start pose. Target equivalence and full-route
clearance/support remain UNKNOWN unless separately established. A 15-degree
threshold is diagnostic only: it does not
change clearance status or actuator permission. The viewer renders the
comparison from the evaluator receipt and labels it as directional context,
while full-route clearance/support remain separate UNKNOWN unless measured.
Core and viewer regressions cover alignment, divergence, bad binding,
incomplete path, invalid gravity, and rendering. No live run has yet exercised
this new linkage.

## Follow-up: clone runtime attempt (2026-11-14 UTC)

The directional comparison was built against the Space Engineers 01_210_014
worker assemblies: the game assembly, packaged mod C# 6 check, and server
plugin compile all completed with zero warnings and errors. Core checks passed
187/187 and the Python suite 82/82. Commit `497afeb` contains the source and
viewer changes.

With clone-only stationary discovery explicitly authorized, two new disposable
copies (`land-red-observe-20261113-e` and `-f`) were staged from the stopped
observation clone `-d`; no existing instance was edited. Clone `-e` was
refused before startup because it lacked the engine-ready network profile.
Clone `-f` carried the current mod and server plugin packages, the existing
Agent Core on truck grid `73396920176713659`, and ran with
`--discovery-only`. Its run `727a7747e7465382f33054b2176f199d` failed before
game readiness with `Error binding server endpoint: Address already in use`
on `0.0.0.0:27017`. The receipt has no command, operation ID, or observations;
no vehicle pose or planner/evaluator result was acquired. A post-failure
read-only port check found no listener, so the owner of the conflicting bind
is unknown. All four observation clones are inactive and the worker reports
zero live servers.

The exact receipts and the captured failure-log tails are in
`artifacts/red-read-only-observation-20261113/land-red-observe-20261113-e-f/`.
Do not retry on an alternate port until the current startup failure is
understood. No movement, protected-instance change, or push occurred.

## Correction: clone discovery recovered on an alternate port (2026-11-14 UTC)

The earlier clone startup blocker above was resolved for the disposable clone,
not by changing the Blue instance. Process-level inspection found Magnetar PID
`3596462` (PPID 1) still running from
`land-nav-v4r1-blue-20261023-p` and holding UDP `127.0.0.1:27017`, while the
managed service unit was inactive. The VRageCage managed-instance inventory
reported zero live servers and did not include this process. Clone F's
`0.0.0.0:27017` bind failure was therefore explained by that observed socket.
The process and Blue instance were left untouched.

A fresh disposable clone E used the supported ports 27018/8768 and completed
read-only discovery with game readiness and scripts loaded. Its run ID is
`2f9e9ef7ef484ec4b3020e96aaae301a`; it shut down cleanly with no command,
operation ID, or operation events. Clones A, D, E, and F are inactive in the
captured managed-instance status. This does not claim all worker processes are
stopped, because the separate Blue Magnetar process remains active.

Two complete Core/discovery samples 75 seconds apart cover five physical grids
and 107 blocks. The truck-root position changed by about 0.0461 m, Core
position by 0.0255 m, and Core forward axis by about 0.582 degrees. The root
grid reports 0.04956 m/s and 0.04566 m/s linear velocity at the two ticks. The
clone was measurably drifting; no movement command or actuator operation was
issued, and the cause of drift is unknown. The tape-measure artifact attempted
eight probes and measured zero, so clearance coverage is incomplete. Tire
contact/support remains unknown. No route target was enabled and no planner
route or evaluator candidate was captured. The planner-to-evaluator diagnostic
linkage therefore remains unexercised live; route target equivalence, swept
clearance, and ground support remain UNKNOWN.

The exact receipt and supporting artifacts are in
`artifacts/red-read-only-observation-20261113/land-red-observe-20261113-e-f/validation-receipt.md`.
No protected instance was altered, and this result does not authorize vehicle
movement.

## Follow-up: current offline regression and receipt-exact replay (2026-11-14 UTC)

Current `dev` HEAD is `159617e`; commits `497afeb` and `159617e` add the
planner-to-evaluator diagnostic linkage and the corrected clone-discovery
receipt, respectively. Existing untracked build/output directories remain
preserved. Revalidation on this checkout passes Voidwright Core 187/187 and
the Python suite 82/82.

The receipt-sized archived Red prefix replays again at exactly 1,133,503 bytes
and SHA-256 `5a7200e5a54de242fc2471cc622a90e9ccefd7edfd4af329e828e226433e827d`,
matching the receipt. Its 13 early `nopath` events remain
`input-invalid`; the listed footprint samples report unknown height with no
obstacle. The viewer shows only those logged sample coordinates and explicitly
keeps physical traversability unknown. The separate route overlay contains the
seven-point logged planner sketch and 68 recorded position samples, but no
continuous executed path or evaluator decision. Width, swept clearance, and
wheel support remain UNKNOWN. Fresh JSON/HTML outputs and their hashes are in
`artifacts/corridor-profiler-20261114-goal-audit/verification-receipt.md`.

The current synthetic evaluator still exposes an exact spatial rejection:
`intruding-side-wall`, station 0–2 m, required width 1.200 m, available
lower-bound width 1.020 m, and right margin −0.200 m. The synthetic same-map
planner comparison remains 9.000 m baseline versus 23.925 m with the 0.35 m
additional footprint margin (553 expansions). This is a reproducible offline
improvement, not evidence of real Red vehicle behavior or a repair of the
archived missing-height path.

The approved clone E discovery produced no route target or planner/evaluator
trace; it records nonzero linear velocity and measurable pose drift. The next
evidence needed for the real loop is a same-run,
non-actuating planner/evaluator capture with exact Red target identity and
route-bound geometry/support. The existing controlled-motion plan remains
unapproved, and this verification does not authorize movement. No deployment,
protected-instance change, cleanup, or push occurred.

## Integration blocker: discovery-only builds cannot profile a Red route (2026-11-14 UTC)

A source-level call-path check confirms why clone E produced no planner/evaluator
route record. `VoidwrightSession.LoadData` sets `labPreflight=null` in the
read-only build; the source comment says this build cannot construct the
component that owns the ordinary wheel-actuation path. `WorldDataTripwireProducer`
creates its static route map only after its W-bound `Evaluate` pipeline reaches
that point. Its supported instance, fixture, and controller/grid bindings are
pinned to the W LAND lab path. The only non-actuating route preview currently
calls `TryGetRouteCommand` from `TryContinueSmoothWReadOnlyPlannerPreview`,
which itself accepts only W's exact fixture and hard-codes the Yellow target.
The other route-command call is inside the lab movement path.

Therefore the approved Red clone's discovery-only build can export Agent Core
and geometry-tape observations but cannot produce a Red-target planner/evaluator
trace. Repeating the same discovery run will not close this gap. The required
engineering step is a Red-bound, actuator-free route-observation path that
emits the exact planner input/result and waypoint list, then runs the existing
evaluator only when exact vehicle geometry and route-bound observations are
available. It must not construct or call the movement adapter; missing 3D
clearance or support stays UNKNOWN. This should be developed and regression
checked offline before any clone integration run. No configuration, gate, or
vehicle-control behavior is changed by this diagnosis.

## Follow-up: saved clone ground evidence detail (2026-11-14 UTC)

Read-only inspection of stopped clone E's saved world reports the Red Zone GPS
at `(7693.85, 8728.5, -16156.82)`, 34 GPS targets, and static platform grid
`99675655745061276` with 5,227 blocks. The captured sector hash is
`b6d0a0e4c251c57b9b314d9beafb52ad854d10a7718dd2420cebfcb16c5587fb`.

The run-bound ground observation at tick 15100 contains 82 underbody ray hits,
all against that same static platform; voxel-terrain hits are zero. The sample
set is marked incomplete and the source explicitly says these underside block
samples do not verify tire collision bounds or continuous support. The recorded
minimum point separation (−0.00955 m) is not an evaluator clearance result. A
separate tape-measure observation attempted eight body probes and measured
zero; each is UNKNOWN because the sphere-boundary and point-ray surface
distances disagree. The raw ground record and copied saved-world inputs are
preserved under `artifacts/corridor-profiler-20261114-goal-audit/clone-e-world/`.
No terrain, tire-support, or route-clearance claim is inferred from these
records.

The saved-sector truck translation and `Right`/`Up`/`Forward` axes at 0.5 m
cell spacing place the Agent Core cell `[0,7,-4]` within 0.02092 m of the
Core position in the tick-9400 runtime snapshot. This cross-capture check
supports the grid-local/world transform; it is not same-tick proof and adds no
terrain, clearance, support, or traversability evidence.

## Read-only motion evidence instrumentation (2026-11-14 UTC)

`LandObservationMotionPolicy` now compares consecutive exact Agent Core
snapshots by run, core, and physical-grid identity. The read-only session emits
the maximum grid-reported linear speed, position-derived speed, orientation
axis rate, and position delta. Incomplete coverage or a stale low-motion
comparison remains UNKNOWN. Reported speed above 0.01 m/s can establish
`drifting` even across a stale interval; a low-motion result is named
`stable_at_samples`, never continuously stationary. No actuator API is called.

Core suite result: 188/188 checks passed, including replay of clone E's 0.04566
m/s latest grid velocity, low-motion sampled instants, stale evidence, and
incomplete coverage. This improves the next observation record but does not
produce the missing Red-target planner/evaluator receipt. The live configured
snapshot endpoint currently reports no snapshot file, so no fresh runtime
evidence or deployment was performed. Remaining route, swept-clearance, and
wheel-support evidence stays UNKNOWN; movement remains unauthorized.

Commit `9f389b2` further labels each global LAND planner result as a
`2d_occupancy_hypothesis` and records physical traversability, full-route swept
clearance, and full-route wheel support as UNKNOWN. The route-search viewer
shows these fields and defaults them to UNKNOWN for older records. Current
regressions pass: Core 188/188 and Python 82/82. Replaying the exact archived
1,133,503-byte log prefix yields 13 `planner_input_invalid` failures and
`geometricTraversability=UNKNOWN`; the prefix hash matches the receipt. The
archive still cannot establish current Red geometry or the root cause in the
historical source revision.

The local Space Engineers server SDK at
`/home/alu52/.local/state/voidwright/tooling-20261015/server-sdk` was found and
used for a source compile check after the earlier SDK lookup missed it. The
Voidwright game project and packaged-script C# 6 compile check both pass with
0 warnings and 0 errors. This validates compilation only; no artifact was
staged or deployed, and no game/runtime session was started.

## Fresh mpai environment status (2026-11-14 UTC)

The local Voidwright MCP process is configured against
`test_suite_world_v2_r3`, not the Red environment; its snapshot file is absent.
That endpoint therefore cannot be used as evidence about current Red geometry.

Read-only checks on mpai found `land-nav-smooth-20261024-k` inactive. Its latest
receipt is cleanly shut down but failed, with the prior `drive-to-coordinate-depth`
action timing out and one fixture edit recorded. Do not start or reuse this
instance for stationary observation without separately resolving its persisted
command and world state. The approved clone E is also inactive and cleanly shut
down; its discovery loaded observation code but did not produce host-preflight
success or a planner route. It remains on staged mod-tree hash
`bf9f541528711a2e6b26fa0eea3d487a4400cccdc32788b27b3f23c42d3af51d`, which
predates the current read-only motion instrumentation.

The worker's managed-instance inventory reports zero live servers, while a
separate process listing finds Magnetar PID `3596462` running the protected
Blue instance `land-nav-v4r1-blue-20261023-p`. This is the known inventory/process
mismatch; it was left untouched. No Red server process was present in that
listing. No clone was started, staged, or modified during this audit.

## 2026-11-14: map evidence propagation and Red observation attempt

Commit `49d8e9c` closes a viewer integration gap: the overhead navigation map
now carries the planner's `2d_occupancy_hypothesis` model and explicit physical
traversability, whole-route swept-clearance, and wheel-support fields through
the route summary into the map's SVG and click inspector. Old logs default all
four fields to `UNKNOWN`. The Python suite passed 84 tests; the 188-check core
suite, mod package C# 6 compile, and server-plugin compile also passed.

With clone-only authorization, a new clone of `land-red-observe-20261113-e`
was staged from commit `49d8e9c`; Agent Core, Red target, package hash, and
command-free discovery state were verified. The first boot failed at the
default server port because the protected Blue process already held it. No
protected instance was changed. A separate clone on checked-unused ports
27027/8777 reached game-ready and loaded the read-only Agent Core marker. Its
terminal receipt records no command, operation, or fixture edit; the clone was
stopped cleanly.

The 43 motion records initially reported drift up to 0.050860 m/s, followed by
stable sampled readings from ticks 3300–4400. Those records explicitly say
`continuousStopProof=false`; they do not certify a continuous stop. The final
Agent Core snapshot contains five grids but marks the physical envelope
unverified and tire dimensions unknown. No planner route, route-search input,
or clearance-evaluator trace was emitted. This did not produce a Red planner
receipt or corridor profile.

The Agent Core snapshot producer run ID and the VRageCage terminal receipt's
`lab_run_id` are distinct and are preserved as separate provenance fields.

An unused empty clone stub remains inactive after the installed
`stage-world --local` wrapper returned `KeyError`. No cleanup was attempted.
The complete receipt and raw observation artifacts are under
`artifacts/red-read-only-observation-20261114/`.

The next engineering blocker remains a Red-bound, actuator-free planner and
evaluator observation path. It must connect the exact geometry and clearance
decision trace to the Red fixture before any corridor visualization can classify
segments beyond `UNKNOWN`.

## 2026-11-14: current-dev stationary clone discovery

Clone `land-red-observe-20261114-k` was staged from the current `dev` package
(`4637314`, staged tree SHA-256
`6806ec508c006bfbe2916028b862b19a7ec3df9998d2ab4e3b8be243667e0b0c`) and the
latest saved state of inactive clone I. The fresh import tree hash is
`b8e37769…`; it differs from I's original import receipt (`488c3805…`), so this
run is explicitly tied to I's later saved state. The clone was started in
discovery-only mode, produced the expected read-only Agent Core marker, and was
stopped cleanly. There was no command, operation ID, or fixture edit.

Worker inventory again reported zero live servers and Blue inactive, while OS
inspection found Magnetar PID 3596462 bound to the protected Blue instance and
holding `127.0.0.1:27017`. A first clone launch using the default port failed
with `Address already in use`. K's disposable config was changed to the
previously successful free ports 27027/8777; Blue was not touched. Clone J was
also staged but its loopback configuration was refused before server startup;
it remains inactive.

The K snapshot covers five physical grids and 107 blocks, but labels the
physical envelope unverified and tire collision dimensions unknown. Motion
records include both drifting and stable-at-sample intervals and all explicitly
lack continuous-stop proof. Ground coverage is incomplete, and only 1 of 8
geometry-tape samples measured. No Red global-route, route-search-input, or
clearance-decision record appeared. This remains stationary read-only
observation of a disposable fixture, not Red planner evidence. The full receipt
and hashed raw artifacts are stored locally under
`artifacts/red-read-only-observation-20261114/land-red-observe-20261114-k/`;
private telemetry remains excluded from Git.

## 2026-11-14: full-route evidence aggregation binding

The offline `LandRoute3DValidationPolicy` previously evaluated each segment
independently and could aggregate traversable decisions even when the segment
inputs belonged to different runs, routes, or observation sequences, or when
the swept reference paths had a spatial gap. It now requires exact shared
run/session/fixture/instance/grid/controller binding, route ID, coordinate
frame and observation source, non-regressing observation/current ticks, vehicle
reference, identical envelope dimensions/version/completeness, and gravity
basis, plus contiguous segment endpoints within 0.01 m. Each segment remains
bound to its own fresh observed start pose; later route segments may use later
ticks. The current input schema does not carry a shared snapshot hash. Missing
identities, non-finite points, mixed evidence, out-of-order samples, and gaps
fail closed as UNKNOWN with the first unverified segment and a specific reason.
This tightens the contract for future full-route planner-to-evaluator linkage;
no production caller is wired to this aggregator yet.

The new regressions cover a valid contiguous route across fresh sequential
ticks, cross-run and cross-route mixing, mismatched vehicle envelopes,
out-of-order samples, and a 0.02 m path gap. The Voidwright Core suite passes
189/189; the mod project and
packaged-script C# 6 compile each pass with 0 warnings and 0 errors;
`git diff --check` passes. These are offline compile and policy results only.
No game was started, no service was deployed, and no vehicle command was issued.

## 2026-11-14: planner-to-evaluator world trajectory contract

Added `LandPlannerTrajectoryAdapter` to convert a complete
`LandHybridRouteResult` from planner map coordinates into the world-space
`TripwireTrajectory` consumed by `VehicleAwareClearancePolicy`. It rejects an
absent or incomplete route, invalid/non-orthogonal map axes or gravity basis,
invalid identity or motion bounds, non-finite poses, and any transformed path
whose length differs from the planner's recorded length by more than 0.01 m.
It preserves every waypoint and does not assign clearance, support, or
traversability.

Synthetic regressions verify world-coordinate conversion and reject a bad map
basis, a planner path-length mismatch, and an incomplete waypoint list. The
Voidwright Core suite passes 190/190; the full mod build and packaged C# 6
compile pass with 0 warnings and 0 errors. This creates a checked core boundary
for future same-run route evaluation, but no game producer calls the adapter
yet and the Red clone still has no route receipt. No game or vehicle was
started.

## 2026-11-14: synthetic planner/evaluator disagreement replay

The end-to-end fixture runs `LandHybridRoutePlanner`, transforms its exact pose
list through `LandPlannerTrajectoryAdapter`, then passes that trajectory to
`VehicleAwareClearancePolicy` with synthetic 3D obstacle and support evidence.
The original evaluator's axis-aligned box expanded by the sphere radius
reported `swept_envelope_intersects_obstacle` at route segment 6. The trace's
exact centerline-to-box distance was 1.335912 m against a 1.1 m sphere radius,
leaving +0.235912 m clearance at that segment. The whole detour's minimum
residual margin was +0.155677 m. The evaluator now compares exact segment-to-box
distance against that same conservative enclosing-sphere radius, so the
synthetic detour is TRAVERSABLE. A control route with the obstacle omitted from
planner occupancy still intersects the actual box and remains BLOCKED. This
demonstrates a geometric over-block correction under this synthetic fixture;
it does not identify the cause of any archived Red failure.

A bounded padding sensitivity sweep was run before the exact sphere-to-box
correction, against the previous AABB-expanded evaluator. With 0.15 m evaluator
margin, planner padding 0.15 m found a 17.942 m route in 169 expanded states
and was rejected at segment 5; padding 0.20 m found 17.938 m in 135 states and
was rejected at segment 6. Padding 0.25, 0.30, 0.40, and 0.50 m returned no
route within fixture bounds. Those results characterize the superseded
over-approximation and must not be read as current evaluator outcomes.

The corrected fixture is a reproducible offline baseline for the next step:
compare its enclosing-sphere result with measured articulated vehicle geometry
and route-bound wheel support, then acquire the corresponding fresh Red
evidence. The Core suite passes 191/191, including this loop and prior
binding/coordinate regressions. No runtime was started and no vehicle moved.

## 2026-11-14: distance solver and receipt replay revalidation

Replayed the preserved receipt-sized Red log prefix using both archived route
and failure replayers. The 1,133,503-byte prefix still matches receipt SHA-256
`5a7200e5a54de242fc2471cc622a90e9ccefd7edfd4af329e828e226433e827d`. The
route replay contains the seven-point logged sketch and 68 position samples,
but records no evaluator segments, support proof, or lateral profile. Failure
replay reproduces 13 early `input-invalid` records, 1,662–7,939 unknown-height
footprint rejections, and 37/37 logged sensor ranges. Swept clearance, wheel
support, and station widths remain UNKNOWN; no geometry was inferred.

The exact segment-to-box solver now also has a deterministic comparison test
against 24 independent dense references, each sampling 8,193 points along the
segment. The Core suite passes 192/192 and the full Python suite 89/89. These
are offline checks only; the configured Red snapshot is still absent, and no
runtime was started or vehicle moved.

## 2026-11-14: continuation audit and clone access boundary

Rechecked the current `dev` checkout at `82983b0b4e313054b1db7a5db52d588cdaea3535`.
The Core suite passes 192/192, the Python suite passes 89/89, and both archived
Red replayers complete against the preserved 1,133,503-byte receipt prefix;
its SHA-256 still matches the receipt. The route output retains the seven-point
logged sketch and 68 executed-position samples, with zero evaluator segments
and no verified support. The archived terrain-height and corridor-geometry
limits remain unchanged.

The current runtime path still has no Red-bound planner/evaluator producer:
the world-data planner and clearance implementation are bound to the W
fixture, while `mcp__voidwright` reports its configured snapshot missing.
The VRageCage client also has no configured worker target in this session
(`VRAGECAGE_HOST` unset, user config absent, and local instance inventory
unavailable). Therefore the separately authorized clone-only staging and
stationary discovery could not be executed here. No clone, service, or
protected instance was changed, and no movement command was issued. The
authorization remains useful once a worker target and current game package
environment are available; no further permission is required for that same
stationary clone scope.

## 2026-11-14: evaluator-guided offline obstacle replanning

Added `LandEvaluatorGuidedRouteSearch` as a bounded core planner/evaluator
loop. It evaluates each proposed route using the existing world-space
`VehicleAwareClearancePolicy`. Only a BLOCKED result naming one exact observed
obstacle with valid bounds can update a private copy of the planar occupancy
map and trigger a retry. Rasterization is capped at 4,096 cells per obstacle.
UNKNOWN, ambiguous/missing geometry, invalid bounds, or retry exhaustion stop
with UNKNOWN; caller-owned map state is not mutated. The result is not a
movement grant, and no runtime caller is wired to it yet.

In the synthetic regression, the initial 9.000 m route crossed a 3D obstacle
omitted from the planar map and was BLOCKED by the evaluator. The observed
obstacle was then projected into the planner map, yielding a 17.942 m detour
that passed the same evaluator with a +0.155677 m minimum envelope margin. A
separate regression confirms missing wheel-support evidence returns UNKNOWN
without retry; an unidentified obstacle also stops as UNKNOWN rather than
creating guessed occupancy. Core tests pass 195/195 and Python tests pass
89/89. No live Red behavior is demonstrated; the feature remains offline and
needs a current game build environment and runtime integration review before it
can influence a vehicle.
