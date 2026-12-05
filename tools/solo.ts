const KIT = "/home/ubuntu/repos/RaceAgainstMachine";
const { resolveBot, buildBotQuiet, runMatch, NO_LIMITS } = await import(KIT + "/runner/src/index.ts");
const spec = resolveBot("/home/ubuntu/repos/feyzarabia-bot");
await buildBotQuiet(spec);
for (const seed of process.argv.slice(2)) {
  const rp = await runMatch({ bots: [spec], seed, laps: 3, limits: NO_LIMITS });
  const r = rp.results[0];
  let ev = [];
  for (let t = 1; t < rp.frames.length; t++) { const a = rp.frames[t][0], p = rp.frames[t-1][0]; if (a[7] > p[7] + 1e-6) ev.push(`t${t}@(${a[0]},${a[1]}) +${(a[7]-p[7]).toFixed(3)}`); }
  console.log(seed, r.status, r.finishTime, "dmg", rp.frames.at(-1)[0][7], ev.join(" "));
}
