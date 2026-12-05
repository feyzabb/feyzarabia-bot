// Diagnostics: node tools/diag.ts <seed>... [--laps 2]  (test harness only: reads hidden mu from the engine)
import { readFileSync } from "node:fs";
const KIT = "/home/ubuntu/repos/RaceAgainstMachine";
const { resolveBot, buildBotQuiet, runMatch, NO_LIMITS } = await import(KIT + "/runner/src/index.ts");
const { generateConditions } = await import(KIT + "/engine/src/physics.ts");
const { generateTrack } = await import(KIT + "/engine/src/generate.ts");
const args = process.argv.slice(2);
const laps = args.includes("--laps") ? Number(args[args.indexOf("--laps") + 1]) : 2;
const seeds = args.filter((a, i) => !a.startsWith("--") && args[i - 1] !== "--laps");
const spec = resolveBot("/home/ubuntu/repos/feyzarabia-bot");
await buildBotQuiet(spec);
const run = async (seed: string, env: Record<string, string>) => {
  const old = { ...process.env };
  Object.assign(process.env, env);
  const logs: string[] = [];
  const rp = await runMatch({ bots: [spec], seed, laps, limits: NO_LIMITS, onLog: (_: number, l: string) => logs.push(l) });
  for (const k of Object.keys(env)) if (old[k] === undefined) delete process.env[k]; else process.env[k] = old[k];
  const nCp = generateTrack(seed).checkpoints.length;
  const lapTick: number[] = [0];
  for (let t = 1; t < rp.frames.length; t++) {
    const cp = rp.frames[t][0][4], pc = rp.frames[t - 1][0][4];
    if (cp > pc && cp % nCp === 0 && cp > 0) lapTick.push(t);
  }
  const lapT = lapTick.slice(1).map((t, i) => ((t - lapTick[i]) * 0.05).toFixed(2));
  const boostS = lapTick.slice(1).map((t, i) => (rp.frames.slice(lapTick[i], t).filter((f: any) => f[0][9]).length * 0.05).toFixed(1));
  const eEnd = rp.frames.at(-1)[0][6];
  const vmax = Math.max(...rp.frames.map((f: any) => f[0][3]));
  return { r: rp.results[0], logs, lapT, boostS, eEnd, vmax, lapTick };
};
for (const seed of seeds) {
  const mu = generateConditions(seed).mu;
  const dumpPath = `/tmp/dump_${seed}.txt`;
  const a = await run(seed, { P_DUMP: dumpPath });
  const b = await run(seed, { P_MUTRUE: mu.join(",") });
  const known = a.logs.filter((l) => l.startsWith("MUKNOWN")).join(" | ");
  const profN = a.logs.filter((l) => l.includes(" prof=")).at(-1)?.split("prof=")[1];
  console.log(`== ${seed} trueMu=${mu.map((x: number) => x.toFixed(4)).join("/")}`);
  console.log(`  learned: ${known}  profileRebuilds=${profN}  ${a.logs.filter((l) => l.startsWith("new max tick")).at(-1)}`);
  console.log(`  normal: ${a.r.status} T=${a.r.finishTime?.toFixed(2)} laps=${a.lapT.join(",")} boostS/lap=${a.boostS.join(",")} energyEnd=${a.eEnd} vmax=${(a.vmax * 3.6).toFixed(0)}km/h`);
  console.log(`  oracle: ${b.r.status} T=${b.r.finishTime?.toFixed(2)} laps=${b.lapT.join(",")}  gap=${(a.r.finishTime - b.r.finishTime).toFixed(2)}s`);
  if (args.includes("--sections")) {
    const rows = readFileSync(dumpPath, "utf8").trim().split("\n").map((l) => l.split(" ").map(Number));
    const t0 = a.lapTick[laps - 1], t1 = a.lapTick[laps] ?? rows.length;
    const sec = new Map<number, { dt: number; dtp: number; brk: number; early: number; full: number; grav: number; n: number; vs: number; ps: number }>();
    for (const r of rows) {
      const [tick, s, v, vt, prof, thr, boost, surf] = r;
      if (tick < t0 || tick >= t1) continue;
      const k = Math.floor(s / 100);
      const e = sec.get(k) ?? { dt: 0, dtp: 0, brk: 0, early: 0, full: 0, grav: 0, n: 0, vs: 0, ps: 0 };
      e.n++; e.dt += 0.05; e.dtp += (v * 0.05) / Math.max(prof, 1);
      if (thr < 0) e.brk++;
      if (thr < 0 && v < prof - 1) e.early++;
      if (thr >= 0.999) e.full++;
      if (surf === 1) e.grav++;
      e.vs += v; e.ps += Math.min(prof, 95);
      sec.set(k, e);
    }
    const list = [...sec.entries()].map(([k, e]) => ({ k, loss: e.dt - e.dtp, ...e })).sort((x, y) => y.loss - x.loss).slice(0, 5);
    for (const e of list)
      console.log(`  sec ${e.k * 100}-${e.k * 100 + 100}m loss=${e.loss.toFixed(2)}s v=${(e.vs / e.n).toFixed(1)} prof=${(e.ps / e.n).toFixed(1)} full=${((100 * e.full) / e.n).toFixed(0)}% brake=${((100 * e.brk) / e.n).toFixed(0)}% earlyBrake=${((100 * e.early) / e.n).toFixed(0)}% gravel=${e.grav}`);
  }
}
