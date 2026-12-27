import { n0, sentence, SITE, usd } from "./data";
import { Turntable } from "./Turntable";

const { design, harness, order, steps, fidelity } = SITE;
const print = order.summary.print;
const cost = order.summary.buy.cost.USD ?? 0;
const blob = (p: string) => `${SITE.repo}/blob/main/${p}`;
const HUB = "https://hub.cadbuildr.com/projects/cadbuildr/open-duck-mini";
const mass = Object.entries(print.filament_g_by_material).map(([m, g]) => `${n0(g)} g of ${m}`).join(" and ");

function Hero() {
  return (
    <header className="hero">
      <div className="hero-text">
        <h1>Open Duck Mini, written in Python</h1>
        <p className="lead">
          The Open Duck Mini v2 rebuilt so that every part is code. Change a number, and the parts, the print plates, the
          wiring and the simulation model change with it.
        </p>
        <p className="actions">
          <a className="button" href={SITE.repo}>Get the code</a>
          <a className="button quiet" href={HUB}>Open it in 3D</a>
        </p>
        <p className="credit">
          The robot is the work of Antoine Pirrone and the Open Duck community.{" "}
          <a href={SITE.upstream}>See the original project</a>
        </p>
      </div>
      <Turntable />
    </header>
  );
}

function Facts() {
  const facts: [string, string][] = [
    [`${n0(order.height_without_antennas_mm / 10)} cm`, "tall, without the antennas"],
    [`${design.actuators.STS3215}`, "STS3215 servos, plus two small ones for the antennas"],
    [`${(design.bom_mass_g / 1000).toFixed(1)} kg`, "with batteries and electronics"],
    [`${print.pieces}`, `printed pieces, on ${print.plates} plates`],
    [`$${n0(cost)}`, `of parts to buy, plus ${order.unpriced.length} without a list price`],
  ];
  return (
    <dl className="facts">
      {facts.map(([v, l]) => (
        <div key={l}><dt>{v}</dt><dd>{l}</dd></div>
      ))}
    </dl>
  );
}

function Inside() {
  return (
    <section>
      <h2>Under the shells</h2>
      <div className="open">
        <img src="assets/open_front.webp" alt="The duck without its shells, from the front: servos, frames, computer, camera, speaker and eyes" loading="lazy" />
        <img src="assets/open_back.webp" alt="The duck without its shells, from the back: two battery cells on a bulkhead, charger and protection boards" loading="lazy" />
      </div>
      <div className="notes">
        <div>
          <h3>Head</h3>
          <p>A Raspberry Pi Zero 2 W, a camera, a speaker, a microphone, two eye LEDs, and a small servo behind each antenna.</p>
        </div>
        <div>
          <h3>Body</h3>
          <p>Two 18650 cells on the back bulkhead, with the charger and protection boards beside them.</p>
        </div>
        <div>
          <h3>Legs</h3>
          <p>Five servos each: three at the hip, one at the knee, one at the ankle. Foot switches feel the ground.</p>
        </div>
      </div>
    </section>
  );
}

function Code() {
  return (
    <section className="band">
      <div className="code-text">
        <h2>One file holds every dimension</h2>
        <p>
          Edit <a href={blob("src/open_duck/params.py")}>params.py</a> and rebuild. The same robot tree gives you the print
          files, the parts list, {harness.runs} routed cables with their cut lengths, the assembly steps and a MuJoCo model.
        </p>
      </div>
      <pre aria-label="Extract of params.py"><code>{`HEAD = dict(
    front_x=101.0, back_x=-97.6,
    top_z=233.9, wall=2.4,
)

"left_knee": J(
    (-35.06, 109.05, -78.724),  # where
    (0, -1, 0),                 # axis
    (-1.5708, 1.5708),          # upstream's range
)`}</code></pre>
    </section>
  );
}

function Upstream() {
  return (
    <section className="split">
      <div>
        <h2>Still the same duck</h2>
        <p>
          Joints, servo positions and shells are measured from the original robot. Each printed part is then compared with the
          original print file by how much of their volume overlaps: 1.0 would be identical.
        </p>
        <p>
          The median over {fidelity.parts} parts is <b>{fidelity.median.toFixed(2)}</b>, and {fidelity.above_08} of them are
          above 0.8. The others differ on purpose.{" "}
          <a href={blob("08_reports/upstream_iou.md")}>See every part and the reasons</a>
        </p>
        <h3>What we changed</h3>
        <ul>
          <li>The head shell and its bottom sheet are one closed print.</li>
          <li>The battery sits on a full-width bulkhead.</li>
          <li>The hip brackets are reshaped so the hips move freely over their whole range.</li>
          <li>The back shell tapers a little further back.</li>
          <li>The knees fold back 25°, not 90°. The ankles, neck and head also turn a little less.</li>
        </ul>
      </div>
      <img src="assets/duck_stand.webp" alt="The duck standing, three-quarter view" loading="lazy" />
    </section>
  );
}

function Print() {
  return (
    <section>
      <h2>Print it on {print.plates} plates</h2>
      <p className="intro">
        {mass}, about {n0(print.time_h)} hours in total on a 256 mm bed, and {print.inserts["M3 standard"]} M3 heat-set
        inserts. Times and weights are estimated from the part volumes.{" "}
        <a href={`${SITE.repo}/releases/latest`}>Download the plates and STLs</a>.
      </p>
      <div className="plates">
        {order.plates.map((p) => (
          <figure key={p.plate}>
            {p.image && <img src={p.image} alt={`Print plate ${p.plate}, ${p.parts} pieces`} loading="lazy" />}
            <figcaption><b>Plate {p.plate}</b> {p.parts} pieces, {n0(p.filament_g)} g, {Number(p.time_h).toFixed(1)} h</figcaption>
          </figure>
        ))}
      </div>
      <details>
        <summary>All {order.parts.length} printed parts and their settings</summary>
        <div className="scroll">
          <table>
            <thead><tr><th>Part</th><th>Name</th><th>Qty</th><th>Material</th><th>Infill</th><th>Supports</th><th>Weight</th></tr></thead>
            <tbody>
              {order.parts.map((r) => (
                <tr key={r.part_number}>
                  <td className="nowrap">{r.part_number}</td><td>{sentence(r.name)}</td><td>{r.quantity}</td>
                  <td>{r.material} {r.color}</td><td>{r.infill_pct}%</td><td>{r.supports}</td><td className="nowrap">{r.filament_g} g</td>
                </tr>
              ))}
            </tbody>
          </table>
        </div>
      </details>
    </section>
  );
}

function Buy() {
  return (
    <section>
      <h2>Buy the rest</h2>
      <p className="intro">
        {order.buy.length} lines, {usd(cost)} at list price. {order.unpriced.length} lines
        have no list price yet, so check those first.
      </p>
      <div className="vendors">
        {order.vendors.map((v) => (
          <details key={v.vendor}>
            <summary><span>{v.vendor}</span><span>{v.total > 0 ? usd(v.total) : "no list price"}</span></summary>
            <ul>
              {v.lines.map((l) => (
                <li key={l.id}>{l.need} × {l.url ? <a href={l.url}>{l.item}</a> : l.item}{l.line_cost ? `, ${usd(Number(l.line_cost))}` : ""}</li>
              ))}
            </ul>
          </details>
        ))}
        <details>
          <summary><span>Cables, plugs and ties</span><span>not in the total</span></summary>
          <ul>
            {order.wiring.map((w) => (
              <li key={w.part_number}>{w.need} × {w.item} ({w.part_number}){w.detail && w.detail !== w.part_number ? `, ${w.detail}` : ""}</li>
            ))}
          </ul>
        </details>
      </div>
    </section>
  );
}

function Build() {
  return (
    <section>
      <h2>Put it together</h2>
      <p className="intro">{steps.length} steps, each a subassembly you can finish and set aside.</p>
      <ol className="steps">
        {steps.map((s) => (
          <li key={s.number}>
            <b>{sentence(s.title.replace(/^Build OD-\d+ /, "").replace(/^Final assembly.*/, "Final assembly"))}</b>
            <span>
              {[s.printed && `${s.printed} printed`, s.bought && `${s.bought} bought`, s.fasteners && `${s.fasteners} screws and inserts`]
                .filter(Boolean).join(", ")}
            </span>
          </li>
        ))}
      </ol>
    </section>
  );
}

function Start() {
  return (
    <section className="band start">
      <h2>Make it yours</h2>
      <pre><code>{`git clone ${SITE.repo}
cd open-duck-mini
uv sync --extra checks --extra sim`}</code></pre>
      <p>
        Open the folder in the <a href="https://cadbuildr.com">CADbuildr Prototype app</a> and run{" "}
        <a href={blob("03_design/view_duck.py")}>view_duck.py</a>. The <a href={`${SITE.repo}#readme`}>README</a> covers the
        rest. Found something wrong, or built a variant? <a href={`${SITE.repo}/issues`}>Tell us in an issue</a>.
      </p>
    </section>
  );
}

export default function App() {
  return (
    <>
      <Hero />
      <main>
        <Facts />
        <Inside />
        <Code />
        <Upstream />
        <Print />
        <Buy />
        <Build />
        <Start />
      </main>
      <footer>
        <p>
          Original design by Antoine Pirrone and the Open Duck community,{" "}
          <a href={SITE.upstream}>Open_Duck_Mini</a>. Both projects are Apache-2.0.
        </p>
        <p>Pictures and models made with <a href="https://cadbuildr.com">CADbuildr</a>.</p>
      </footer>
    </>
  );
}
