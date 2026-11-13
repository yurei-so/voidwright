# LAND Geometry Observatory

`tools/land_geometry_observatory.py` consumes the existing read-only W exports:
`land-geometry-tape-measure-v2.json`, `ground-clearance-observation-v2.json`,
and optional same-run host/mod preflight receipts. It emits a versioned JSON
snapshot bundle, a render manifest, and inspectable PNGs. It performs no game
API calls and changes no vehicle or world state.

## Run

From the Voidwright checkout:

```sh
python3 tools/land_geometry_observatory.py \
  --tape-json /path/to/land-geometry-tape-measure-v2.json \
  --ground-json /path/to/ground-clearance-observation-v2.json \
  --agent-snapshot-json /path/to/agent-core-snapshot-v1.json \
  --host-preflight-json /path/to/host-preflight-snapshot-latest.json \
  --mod-preflight-json /path/to/mod-preflight-evidence.json \
  --run-id <exact-32-character-run-id> \
  --output-dir /path/to/geometry-observatory
```

Install Pillow for PNG output (`python3-pil` on Debian-family systems). With
`--view top|front|rear|left|right|underside|three_quarter|probe_focus`, the tool
renders one vehicle view; without it, it renders all eight. `--probe-id` selects
the sample shown in the probe close-up. Custom orthographic views accept
`--view custom --camera-position X,Y,Z --camera-target X,Y,Z --camera-up X,Y,Z`
in world coordinates. Separate ground-ray images are emitted when their capture
tick differs from the tape capture.

## Evidence rules

- The tool refuses a tape source that is not bound to W's pinned root grid, and
  refuses ground/preflight sources with mismatched grid, Agent Core, or run IDs.
- Tape and ground layers are combined into one coherent view only when the root
  grid, exact Agent Core, and simulation tick match. Agent Core nominal block
  boxes render only when their capture tick matches the wheel/probe tape.
  Different-tick data is retained in separate views and marked non-coherent in
  the snapshot bundle.
- A sphere/ray disagreement is purple. A confirmed physics hit is red. Reported
  wheel collision dimensions are yellow wireframe. Unobserved space stays gray
  and is never recolored as free space. This renderer never creates a swept
  volume, terrain mesh, tire contact patch, target corridor, or support claim.
- The PNG contains source run, grid, capture tick, geometry status, and preflight
  context. The JSON snapshot retains the raw source rows plus provenance. The
  manifest records image dimensions, projection, source ticks, and preflight
  results.
- Optional sphere-overlap candidate IDs are bound to the exact enrolled chassis
  grid and include entity `WorldAABB` only as a conservative proxy. The AABB is
  never presented as the queried collision surface.

## Current W demonstration

Run `af5e49ee31df3314a8d4f7bc6bf62226` produced the first image set under
`deployments/smooth-operator-w-20261028-drive-mode/geometry-observatory/` in
the deployment checkout. Tape capture tick 5500 and ground-ray capture tick
5800 are intentionally separate. The former has four measured wheel collision
dimension records, one usable chassis sample out of eight, three query
disagreements, and four probes without a chassis collision hit. The latter has
82 block-cell rays, zero voxel-terrain hits, and 82 hits on other/static-grid
surfaces. These observations do not establish terrain support or a safe path.

The recorded preflight was host 9/10 and mod 7/10. Host controller readiness
failed because the grid handbrake and all four wheel handbrakes were active;
the mod was waiting for matching host approval. No actuator command was
dispatched. W is not cleared to drive by this observatory output.

Run `04444bdaaee1bbbb86f0d068ab4bd303` is a newer, read-only discovery capture
using staged mod tree `c664b0edbe92a2aa2d7a30a2d30a80a451d38480996cc5589a08caca435a2eed`
and plugin tree `c434cc01eac02d0b8b6c03446db5aab5c9dcb1b19fa4eafb41dd2219788bb270`.
Its tape, ground, and Agent Core snapshots all match W root grid
`73396920176713659`, Agent Core `159134837473620100`, and simulation tick 4900.
The physical-grid snapshot names the root `Codex Truck`, includes four
mechanical wheel subgrids, and reports complete grid/block inventory. The
ground producer still returned 82 other/static-grid hits, zero terrain hits,
and incomplete continuous support evidence.

The new run's underside tape had 3 measured samples and 5 UNKNOWN samples.
Three UNKNOWN samples had sphere/ray disagreements. For `underside-35`, the
terrain-normal point ray hit the exact root grid at 1.22879 m (block cell
`[0,4,1]`, subtype `SmallBlockArmorSlope2Base`), while the 25 mm sphere-overlap
boundary yielded a clearance interval of 0.70577–0.71067 m. Bounded candidate
capture identified the root grid, cockpit, suspension, and armor-panel entity
IDs; each maps back to W's exact root grid in the same-tick Agent Core snapshot.
The candidate `WorldAABB` boxes are proxies only and do not identify which
surface physically touched the sphere.

The installed SDK documents `GetIntersectionWithSphere(..., volumetricTest:
false)` as physical-shape testing. The producer's `CastRay(..., 0)` and sphere
query do not share a returned contact point or an identical query contract.
Therefore the new evidence rules out an unsupported claim that the sphere
result is merely an AABB hit, but it still does not explain the 0.52 m
disagreement. The close-up shows both query distances and nearby candidate
proxies; keep this measurement UNKNOWN until a surface-level cause is
established. The focused image intentionally omits whole-grid proxies and
full-vehicle context so the selected ray remains visible.

A fresh same-session preflight was then run as `preflight-only` under run
`cd2cdd6d7c36ee83ee55b711f4e94359`. Exact grid, controller, camera, and all
four suspension bindings passed. The host preflight was 9/10: its single
`controller_readiness` failure verified `gridHandBrake=True` and
`handbrake=1` on all four wheels. This withheld host movement approval. The
mod preflight was 7/10 and also failed closed: chassis cell-envelope
clearance was 0.22261 m against the existing 0.25 m requirement, the mod API
could not read brake input state, and current host approval was absent. The
mod movement-interface check remained UNKNOWN. All four wheel brake and
parking-brake flags remained enabled. Dispatch was `none`. Speed rose from
0.024 to 0.059 m/s during the observation with gravity projected 0.075 m/s²
along the vehicle forward axis; this is passive drift evidence, not
controlled movement. The exact run was stopped and a fresh terminal receipt
confirmed `clean_shutdown=true`; W is inactive. See
`deployments/smooth-operator-w-20261028-drive-mode/geometry-observatory/run-cd2cdd6d7c36ee83ee55b711f4e94359/`.

Codex visually inspected all primary vehicle views and the regenerated
probe-focus PNG. The focus view clearly shows the point-ray chassis contact
at 1.22879 m and the earlier sphere-overlap interval near 0.708 m. No view
turns the partial observations into a swept-path, contact-patch, or terrain
support guarantee.

Focused renderer regression tests:

```sh
python3 -m unittest tests.test_land_geometry_observatory -v
```
