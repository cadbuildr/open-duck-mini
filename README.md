# Open Duck Mini, CADbuildr edition

[Open Duck Mini v2](https://github.com/apirrone/Open_Duck_Mini), the small bipedal robot by Antoine Pirrone and the Open
Duck community, with the whole mechanical design rebuilt as Python code by [CADbuildr](https://cadbuildr.com). Change a dimension and the parts, the
bill of materials, the print plates, the wiring and the simulation model all follow.

![Open Duck Mini, rendered in CADbuildr Prototype](preview.png)

[Project page](https://cadbuildr--open-duck-mini.cadbuildr.io/) ·
[Turn it around in 3D](https://hub.cadbuildr.com/projects/cadbuildr/open-duck-mini) ·
[Upstream project](https://github.com/apirrone/Open_Duck_Mini)

## What's in it

- **The robot, about 43 cm tall.** 14 Feetech STS3215 joints (5 per leg, 4 in the neck and head) and 2 SG90 antennas, with
  upstream's joint positions.
- **35 printed parts, 47 pieces, laid out on 8 plates.** Download the plates, STLs and shopping lists from the
  [latest release](https://github.com/cadbuildr/open-duck-mini/releases/latest). Material, orientation and supports are in
  the [print list](05_manufacturing/print_list.csv).
- **Everything to buy, by vendor**, in the [ordering guide](00_admin/ordering.md) and the [full BOM](06_bom/bom.csv).
- **The wiring.** Every cable is routed on the robot, with [cut lengths and connectors](08_reports/harness/cables.csv).
- **18 assembly steps**, generated from the assembly tree ([steps.json](07_assembly/steps.json)).
- **A MuJoCo model** exported from the same code, with a [stand test](08_reports/stand_sim.md).

## How close is it to upstream?

The joints, servo positions and shell shapes are measured from the upstream meshes, and 33 of the 35 printed parts are compared
with an upstream file by volume overlap (IoU: 1.0 is identical). The table is in
[upstream_iou.md](08_reports/upstream_iou.md), with the reason for each part that differs on purpose. The main ones:

- The head shell and its bottom sheet are one closed print.
- The battery sits on a full-width bulkhead instead of upstream's battery lid.
- The hip brackets are reshaped so the hips move freely over upstream's whole range.
- The back shell tapers a little further back.
- Some joints turn less than upstream's. The knees fold back 25°, not 90°: the thigh covers keep upstream's rim, and the
  shins stop against it. The ankles, neck pitch, head pitch and head yaw are shorter too. The ranges are in `REACH_DEG`
  in `src/open_duck/params.py`; check them before you run an upstream walking policy.

The [decision log](00_admin/decisions.md) has the rest.

## Use it

You need [uv](https://docs.astral.sh/uv/) and, to see the robot, the [CADbuildr Prototype app](https://cadbuildr.com).

```bash
git clone https://github.com/cadbuildr/open-duck-mini && cd open-duck-mini
uv sync --extra checks --extra sim
```

Open the folder in the Prototype app and run one of the views in `03_design/`: `view_duck.py` for the whole robot,
`view_leg.py`, `view_trunk.py` and `view_head.py` for the insides, `view_plates.py` for the print plates.

All dimensions are in `src/open_duck/params.py`. Each part of the body has its own module next to it: `leg`, `trunk`,
`neck`, `head`, `electronics`.

### Regenerate the files

Run `03_design/view_robot.py` in the Prototype app and export its meshes as JSON (`out/meshes.json`). The scripts read that
file:

```bash
uv run python scripts/order/make_order.py out/meshes.json --doc 00_admin/ordering.md     # STL, 3MF plates, shopping lists
uv run python scripts/cad/review.py out/meshes.json --report 08_reports/review.md        # interference, fits, joint sweep, printability
uv run python scripts/publish/publish_project.py out/meshes.json                         # BOM, print list, assembly steps
uv run python scripts/publish/showcase.py out/meshes.json                                # wiring tables, mass properties
uv run python -m open_duck.sim out/meshes.json --report 08_reports/stand_sim.md          # MuJoCo model and stand test
uv run python scripts/review/compare_upstream.py out/meshes.json                         # comparison with upstream
```

## Folders

| folder | contents |
|---|---|
| `00_admin` | decision log, ordering guide, measurements of the upstream robot |
| `03_design` | views to open in the Prototype app |
| `05_manufacturing` | print list: profile, material and orientation per part |
| `06_bom` | bill of materials |
| `07_assembly` | assembly steps |
| `08_reports` | design review, comparison with upstream, stand test, mass, wiring |
| `src/open_duck` | the design |
| `scripts` | exports, checks and reports |

## Credits and license

The robot is the work of [Antoine Pirrone](https://github.com/apirrone) and the Open Duck community, Apache-2.0. This version
is Apache-2.0 too; see [LICENSE](LICENSE) and [NOTICE](NOTICE). No upstream file is copied here: the geometry is rebuilt
from measurements.
