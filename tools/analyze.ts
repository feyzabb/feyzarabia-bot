// node tools/analyze.ts <botDir> <seed> [laps]  -- prints damage / grass events with bot debug lines around them.
import { resolve, dirname } from "node:path";
import { fileURLToPath } from "node:url";
const KIT = process.env.KIT ?? resolve(dirname(fileURLToPath(import.meta.url)), "../../RaceAgainstMachine");
const { resolveBot, buildBotQuiet, runMatch, NO_LIMITS } = await import(KIT + "/runner/src/index.ts");
const { generateConditions, Track } = await import(KIT + "/engine/src/index.ts");
const [dir, seed, lapsS] = process.argv.slice(2);
const spec = resolveBot(resolve(dir!));
buildBotQuiet(spec);
process.env.RAMDEBUG = "/tmp/ramdbg-" + seed + ".log";
const rp = await runMatch({ bots: [spec], seed: seed!, laps: Number(lapsS ?? 2), limits: NO_LIMITS });
const { readFileSync } = await import("node:fs");
const logs = readFileSync(process.env.RAMDEBUG, "utf8").split("\n");
const back = Number(process.env.BACK ?? 12);
const tr = new Track(rp.track);
console.log("mu", generateConditions(seed!).mu, "result", rp.results[0].status, rp.results[0].finishTime);
let pd = 0, ps = 0;
rp.frames.forEach((f: any, t: number) => {
  const c = f[0];
  const pr = tr.project(c[0], c[1]);
  if (c[7] > pd + 1e-9 || (c[8] === 2 && ps !== 2)) {
    console.log(`tick ${t - 1}: dmg ${pd}->${c[7]} surf ${c[8]} speed ${c[3]} seg ${pr.seg} dist ${pr.dist.toFixed(2)} halfw ${(pr.width / 2).toFixed(2)} kerb ${tr.kerbs[pr.seg]}`);
    for (const l of logs) { const m = /^T(\d+) /.exec(l); if (m && +m[1] >= t - 1 - back && +m[1] <= t - 1 && (+m[1] - t) % 2 === 0) console.log("   ", l); }
  }
  pd = c[7]; ps = c[8];
});
