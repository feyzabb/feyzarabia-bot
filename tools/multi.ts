// Multi-car test: node tools/multi.ts <botDir> [--n 12] [--laps 3] [--jobs 2] [--other starters/cpp] [--copies 3]
import { resolve, dirname } from "node:path";
import { fileURLToPath } from "node:url";
const KIT = process.env.KIT ?? resolve(dirname(fileURLToPath(import.meta.url)), "../../RaceAgainstMachine");
const { resolveBot, buildBotQuiet, runMatch } = await import(KIT + "/runner/src/index.ts");
const args = process.argv.slice(2);
const opt = (k: string, d: string) => { const i = args.indexOf(k); return i >= 0 ? args[i + 1]! : d; };
const mine = resolveBot(resolve(args[0]!));
const other = resolveBot(resolve(KIT, opt("--other", "starters/cpp")));
for (const s of [mine, other]) { const b = buildBotQuiet(s); if (!b.ok) { console.error(b.output); process.exit(1); } }
const copies = Number(opt("--copies", "3")), laps = Number(opt("--laps", "3"));
const bots = [...Array(copies).fill(mine), other];
const seeds = Array.from({ length: Number(opt("--n", "12")) }, (_, i) => `m${i + 1}`);
async function pool<T>(tasks: (() => Promise<T>)[], n: number) {
  const out: T[] = new Array(tasks.length); let next = 0;
  await Promise.all(Array.from({ length: n }, async () => { while (next < tasks.length) { const i = next++; out[i] = await tasks[i]!(); } }));
  return out;
}
const rows = await pool(seeds.map((seed) => async () => {
  let rp = await runMatch({ bots, seed, laps });
  if (rp.results.some((r: any) => r.status === "timeout")) rp = await runMatch({ bots, seed, laps });
  const dmg = bots.map((_, i) => { let d = 0; for (const f of rp.frames) if (f[i][5] === 0) d = Math.max(d, f[i][7]); return d; });
  return { seed, res: rp.results.map((r: any) => r.status), times: rp.results.map((r: any) => r.finishTime), dmg };
}), Number(opt("--jobs", "2")));
let dnf = 0, dmgSum = 0, tSum = 0, tN = 0;
for (const r of rows) {
  for (let i = 0; i < copies; i++) { if (!r.times[i]) dnf++; else { tSum += r.times[i]; tN++; } dmgSum += r.dmg[i]; }
  console.log(r.seed.padEnd(5), r.res.join(","), r.times.map((t: number) => t ? t.toFixed(1) : "-").join(" "), "dmg", r.dmg.map((d: number) => d.toFixed(2)).join(" "));
}
console.log(`MULTI mine DNF=${dnf}/${rows.length * copies} avgTime=${(tSum / Math.max(1, tN)).toFixed(2)} dmgSum=${dmgSum.toFixed(3)}`);
