// Multi-car test: node tools/multi.ts <botDir> [--n 12] [--laps 3] [--jobs 2] [--other starters/cpp] [--copies 3]
import { resolve, dirname } from "node:path";
import { fileURLToPath } from "node:url";
const KIT = process.env.KIT ?? resolve(dirname(fileURLToPath(import.meta.url)), "../../RaceAgainstMachine");
const { resolveBot, buildBotQuiet, runMatch, NO_LIMITS } = await import(KIT + "/runner/src/index.ts");
const args = process.argv.slice(2);
const opt = (k: string, d: string) => { const i = args.indexOf(k); return i >= 0 ? args[i + 1]! : d; };
const mine = resolveBot(resolve(args[0]!));
const other = resolveBot(resolve(KIT, opt("--other", "starters/cpp")));
for (const s of [mine, other]) { const b = buildBotQuiet(s); if (!b.ok) { console.error(b.output); process.exit(1); } }
const copies = Number(opt("--copies", "3")), laps = Number(opt("--laps", "3"));
const bots = [...Array(copies).fill(mine), other];
const seeds = args.includes("--seeds") ? opt("--seeds", "").split(",") : Array.from({ length: Number(opt("--n", "12")) }, (_, i) => `m${i + 1}`);
async function pool<T>(tasks: (() => Promise<T>)[], n: number) {
  const out: T[] = new Array(tasks.length); let next = 0;
  await Promise.all(Array.from({ length: n }, async () => { while (next < tasks.length) { const i = next++; out[i] = await tasks[i]!(); } }));
  return out;
}
const rows = await pool(seeds.map((seed) => async () => {
  const lim = args.includes("--nolimits") ? { limits: NO_LIMITS } : {};
  let rp = await runMatch({ bots, seed, laps, ...lim });
  if (rp.results.some((r: any) => r.status === "timeout")) rp = await runMatch({ bots, seed, laps });
  const dmg = bots.map((_, i) => { let d = 0; for (const f of rp.frames) if (f[i][5] === 0) d = Math.max(d, f[i][7]); return d; });
  if (args.includes("--diag")) {
    for (let t = 1; t < rp.frames.length; t++) for (let i = 0; i < bots.length; i++) {
      const a = rp.frames[t][i], p = rp.frames[t - 1][i];
      if (a[7] > p[7] + 1e-6 && a[5] === 0) {
        let near = -1, nd = 1e9;
        for (let j = 0; j < bots.length; j++) if (j !== i) { const d = Math.hypot(rp.frames[t][j][0] - a[0], rp.frames[t][j][1] - a[1]); if (d < nd) { nd = d; near = j; } }
        const pj = rp.frames[t - 1][near];
        const sp = (f: any) => Math.hypot(f[3] ?? 0, f[4] ?? 0);
        console.log(`  ${seed} t${t} car${i} +${(a[7] - p[7]).toFixed(3)} near car${near} d=${nd.toFixed(2)} f=${JSON.stringify(p.slice(0, 7).map((x: number) => +x.toFixed(2)))} o=${JSON.stringify(pj.slice(0, 7).map((x: number) => +x.toFixed(2)))}`);
      }
    }
  }
  const byId = bots.map((_, i) => rp.results.find((r: any) => r.id === i));
  return { seed, res: byId.map((r: any) => r.status), times: byId.map((r: any) => r.finishTime), dmg };
}), Number(opt("--jobs", "2")));
let dnf = 0, dmgSum = 0, tSum = 0, tN = 0;
for (const r of rows) {
  for (let i = 0; i < copies; i++) { if (!r.times[i]) dnf++; else { tSum += r.times[i]; tN++; } dmgSum += r.dmg[i]; }
  console.log(r.seed.padEnd(5), r.res.join(","), r.times.map((t: number) => t ? t.toFixed(1) : "-").join(" "), "dmg", r.dmg.map((d: number) => d.toFixed(2)).join(" "));
}
const maxD = Math.max(...rows.flatMap((r) => r.dmg.slice(0, copies)));
console.log(`MULTI mine DNF=${dnf}/${rows.length * copies} avgTime=${(tSum / Math.max(1, tN)).toFixed(2)} dmgSum=${dmgSum.toFixed(3)} perCar=${(dmgSum / (rows.length * copies)).toFixed(3)} maxCar=${maxD.toFixed(3)}`);
