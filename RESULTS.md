# Sonuclar / Results

Bench = `npm run bench` (10 training tracks, 2 laps, starter = 100).
Random = `tools/eval.ts --seeds rand --n 30` (seeds 1–30, 2 laps, vs starter reference times).
Worst tick = runner-measured max ms/tick in a solo race pinned to one core (`taskset`); bot-internal compute in parentheses.

| Version | Change | Bench | Bench DNFs | Random (30) | Random DNFs | Worst tick |
|---|---|---|---|---|---|---|
| old-bot (Python) | baseline, branch `old-bot` | 148.4 | 0/10 | 153.2 | 0/30 | 3.6 ms (0.75 ms) |
| new-bot v1 (C++) | min-curvature line, friction-circle speed profile, exact mu inference from physics inversion, tick-0 grip probe, hybrid boost, recovery | 155.8 | 0/10 | 160.8 | 0/30 | 13.4 ms (see note) |

Note: tick times above 3 ms come from process scheduling in the shared runner, not compute;
the bot's per-tick CPU time is well below 1 ms.
| new-bot v2 (C++) | traffic: offset-line passing, follow distance, stay on own side when alongside | 155.8 | 0/10 | 160.8 | 0/30 | solo unchanged |

Multi-car (`tools/multi.ts`, 3 copies + starters/cpp, 3 laps, 10 seeds): damage sum 6.59 → 2.16, all own cars finish (excluding harness timeouts).

## Timing check (bot pinned with `taskset -c 0`)

| Test | Result |
|---|---|
| `npm run bench`, 5 runs | 155.8 every run, 10/10 finished |
| Runner-measured worst tick, 5 bench runs (3 races in parallel) | 13.3–15.0 ms |
| Runner-measured worst tick, 1 race at a time | 11.9 ms |
| Bot-internal worst tick (read line → flush), 1 race at a time | < 1 ms CPU, no tick over 3 ms wall |
| Bot-internal on core 5 (quiet core), 3 in parallel | no tick over 3 ms wall |
| Startup (first tick) | 20–30 ms |

Ticks over 8 ms come from the local runner (it timestamps the reply when Node's event loop reads the pipe) and from other load on core 0; they do not repeat at the same tick across identical runs. The bot writes one line + `fflush` per tick and about 30 stderr lines per race.
