import raw from "./data/site.json";

// Shape of src/data/site.json (scripts/publish/site_data.py). CSV-derived rows keep their string cells.
export type Row = Record<string, string>;
export interface Site {
  repo: string;
  upstream: string;
  design: { dof: number; actuators: Record<string, number>; bom_mass_g: number };
  harness: { runs: number; connectors: number };
  order: {
    height_without_antennas_mm: number;
    printer: string;
    summary: {
      print: {
        parts: number; pieces: number; plates: number; time_h: number;
        filament_g_by_material: Record<string, number>; inserts: Record<string, number>;
      };
      buy: { cost: Record<string, number> };
    };
    parts: Row[];
    plates: (Row & { image: string | null })[];
    vendors: { vendor: string; total: number; unpriced: number; lines: Row[] }[];
    buy: Row[];
    wiring: { part_number: string; item: string; need: number; detail: string }[];
    unpriced: string[];
  };
  steps: { number: number; title: string; printed: number; bought: number; fasteners: number }[];
  fidelity: { parts: number; median: number; above_08: number };
}

export const SITE = raw as unknown as Site;
export const usd = (v: number) => `$${v.toLocaleString("en-US", { minimumFractionDigits: 2, maximumFractionDigits: 2 })}`;
export const n0 = (v: number | string) => Math.round(Number(v)).toLocaleString("en-US");

/** "SHELL, BODY, BACK" → "Shell, body, back", keeping part codes such as BNO055 in capitals. */
export const sentence = (s: string) => {
  const t = s.split(" ").map((w) => (/\d/.test(w) ? w : w.toLowerCase())).join(" ");
  return t.charAt(0).toUpperCase() + t.slice(1);
};
