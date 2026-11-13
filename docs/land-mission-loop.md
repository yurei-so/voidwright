# LAND mission loop

The mod-owned depth controller now records an explicit run-scoped LAND lifecycle:
`AcquirePose -> Sense -> Plan -> Validate -> Drive -> Assess -> Replan`. The same
adapter retains this state while it updates local curvature plans, so local
replanning does not create a new movement authorization. The existing exact
controller/grid/camera binding, fresh sensor requirement, swept-volume and wheel
support Tripwire, speed command bound, per-operation path reserve, and wheel
neutralization checks remain the dispatch gates.

Every control interval uses the current exact controller pose and fresh sensor
evidence. It recomputes local guidance, validates the proposed curved swept path,
and only then writes the owned wheel overrides. A clearance failure remains
blocked; no recovery path reverses or bypasses an unknown region. A local arrival
is logged as `ArrivalCandidate`; only the host can confirm stable arrival.

Progress checks use bounded windows. The 180-tick no-motion window follows the
existing host no-motion timeout. The 600-tick goal-progress window covers ten
seconds of low-speed operation. A turning maneuver counts as useful progress if
either Green distance improves by at least 0.05 m or absolute target bearing
improves by at least 0.015 rad. Those bearing thresholds are below the prior W
turn response of about 0.07 rad/m. With at least 0.25 m of measured path and no
improvement in either measure, the operation stops as no-goal-progress. Invalid
measurements fail closed.

## Experiment-wide W accounting

The mod's existing 3 m per-operation path cap remains intact. The W-side mission
ledger adds each unique terminal operation's measured controller path once and
preserves the 100 m experiment cap and 10 m shakedown cap across server starts.
An operation is accepted only with exact W/run/operation bindings, the Green
target and 0.10 m/s command ceiling, 10/10 host preflight, terminal controller
path telemetry, four-wheel neutral readback, and clean shutdown. The ledger
hashes its operation history and the canonical receipt content. Do not count
receipts from earlier experiments.

Create a new mission ledger, then record only newly stopped W receipts:

```sh
python3 worker/land-mission-ledger.py create <ledger.json> <fresh-32-hex-mission-id>
python3 worker/land-mission-ledger.py record <ledger.json> <fresh-stopped-W-receipt.json> shakedown
python3 worker/land-mission-ledger.py status <ledger.json>
python3 worker/land-mission-ledger.py checkpoint <ledger.json> --passed
python3 worker/land-mission-ledger.py record <ledger.json> <fresh-stopped-W-receipt.json> extended
```

Set the shakedown checkpoint to passed only after reviewing fresh telemetry for
safe sensing, multiple local plan transitions, useful progress, bounded
curvature, speed, and stop behavior. A failed or unreconciled receipt must stop
the mission. Never create a second ledger to reset the 100 m allowance.

The ledger is an accounting and continuation gate for the authorized disposable
W mission. It does not grant actuator authority; the existing worker, plugin,
preflight, and mod gates remain independently required for every run.
