// Evaluate a bot on many seeds in parallel.
// node tools/eval.ts <botDir> [--seeds bench|s1-50|both] [--laps 2] [--jobs 6] [--ref file]
import { existsSync, readFileSync, writeFileSync } from "node:fs";
import { resolve, dirname } from "node:path";
import { fileURLToPath } from "node:url";
const KIT = process.env.KIT ?? resolve(dirname(fileURLToPath(import.meta.url)), "../../RaceAgainstMachine");
const { resolveBot, buildBotQuiet, runMatch, NO_LIMITS } = await import(KIT + "/runner/src/index.ts");
const { generateConditions } = await import(KIT + "/engine/src/index.ts");

const args = process.argv.slice(2);
const opt = (k: string, d: string) => { const i = args.indexOf(k); return i >= 0 ? args[i + 1]! : d; };
const botDir = resolve(args[0]!);
const laps = Number(opt("--laps", "2"));
const jobs = Number(opt("--jobs", "6"));
const which = opt("--seeds", "both");
const quiet = args.includes("--quiet");
let seeds: string[] = [];
if (which === "bench" || which === "both") seeds.push(...Array.from({ length: 10 }, (_, i) => `antrenman-${i + 1}`));
if (which === "rand" || which === "both") seeds.push(...Array.from({ length: Number(opt("--n", "50")) }, (_, i) => `${i + 1}`));
const refFile = resolve(dirname(fileURLToPath(import.meta.url)), `ref-times-${laps}.json`);

const spec = resolveBot(botDir);
const b = buildBotQuiet(spec);
if (!b.ok) { console.error(b.output); process.exit(1); }
const ref: Record<string, number> = existsSync(refFile) ? JSON.parse(readFileSync(refFile, "utf8")) : {};
const makeRef = args.includes("--make-ref");

async function pool<T>(tasks: (() => Promise<T>)[], n: number) {
  const out: T[] = new Array(tasks.length); let next = 0;
  await Promise.all(Array.from({ length: n }, async () => { while (next < tasks.length) { const i = next++; out[i] = await tasks[i]!(); } }));
  return out;
}
const rows = await pool(seeds.map((seed) => async () => {
  let rp = await runMatch({ bots: [spec], seed, laps, limits: makeRef ? NO_LIMITS : undefined });
  if (rp.results[0].status === "timeout") rp = await runMatch({ bots: [spec], seed, laps });
  const r = rp.results[0]; const c = rp.cars[0];
  const last = rp.frames[rp.frames.length - 1][0];
  let grass = 0, dmg = 0; for (const f of rp.frames) if (f[0][5] === 0) { if (f[0][8] === 2) grass++; dmg = Math.max(dmg, f[0][7]); }
  const mu = generateConditions(seed).mu.map((m: number) => m.toFixed(3)).join("/");
  return { seed, status: r.status, time: r.finishTime, maxMs: c.maxMs, avgMs: c.avgMs, startup: c.startupMs, damage: dmg, grass, mu };
}), jobs);
if (makeRef) { for (const r of rows) if (r.time) ref[r.seed] = r.time; writeFileSync(refFile, JSON.stringify(ref, null, 1)); }
let tmo = 0; for (const r of rows) if (r.status === "timeout") tmo++;
let score = 0, dnf = 0, maxMs = 0, totalDmg = 0, grass = 0;
for (const r of rows) {
  const s = r.time && ref[r.seed] ? (100 * ref[r.seed]!) / r.time : 0;
  score += s; if (!r.time) dnf++; maxMs = Math.max(maxMs, r.maxMs); totalDmg += r.damage; grass += r.grass;
  if (!quiet || !r.time || r.damage > 0) console.log(`${r.seed.padEnd(13)} ${(r.time ? r.time.toFixed(2) : r.status).padStart(9)} score ${s.toFixed(1).padStart(6)} dmg ${r.damage.toFixed(3)} grass ${String(r.grass).padStart(4)} max ${r.maxMs.toFixed(2)}ms start ${r.startup.toFixed(0)}ms mu ${r.mu}`);
}
const benchRows = rows.filter((r) => r.seed.startsWith("antrenman"));
const benchScore = benchRows.reduce((a, r) => a + (r.time && ref[r.seed] ? (100 * ref[r.seed]!) / r.time : 0), 0) / Math.max(1, benchRows.length);
const randRows = rows.filter((r) => !r.seed.startsWith("antrenman"));
const randScore = randRows.reduce((a, r) => a + (r.time && ref[r.seed] ? (100 * ref[r.seed]!) / r.time : 0), 0) / Math.max(1, randRows.length);
console.log(`SUMMARY bench=${benchScore.toFixed(2)} rand=${randScore.toFixed(2)} DNF=${dnf}/${rows.length} (timeouts ${tmo}) maxMs=${maxMs.toFixed(2)} dmg=${totalDmg.toFixed(3)} grassTicks=${grass}`);
