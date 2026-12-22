# Open Duck Mini site

Vite + React page for the duck, built entirely from repo data. `npm run build` first runs
`scripts/publish/site_data.py` (with the repo's `.venv`), which reads the design (`build_robot()`), the wiring harness
(`build_harness()`), `06_bom/bom.csv`, `07_assembly/steps.json` and the order-pack snapshot `00_admin/order_pack.json`
(`scripts/order/make_order.py --doc`), and writes `src/data/site.json`.

```bash
npm install && npm run build   # writes ../site, the folder the project page is served from
```

Images in `public/assets/` are CADbuildr Prototype screenshots. Re-take them after a geometry change:

- `turn/NN.webp`: `03_design/view_duck_step.py`, one frame every 10 degrees, transparent background
- `open_front.webp`, `open_back.webp`: `03_design/view_duck_open.py`
- `duck_stand.webp`: `03_design/view_duck.py`
- `plates/plate_NN.webp`: `03_design/view_plates.py`, one plate per run, seen from the top
- `card.png`: the link preview, 1200 x 630
