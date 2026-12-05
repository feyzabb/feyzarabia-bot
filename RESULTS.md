# Sonuclar / Results

Bench = `npm run bench` (10 training tracks, 2 laps, starter = 100).
Random = `tools/eval.ts --seeds rand --n 30` (seeds 1–30, 2 laps, vs starter reference times).
Worst tick = runner-measured max ms/tick in a solo race pinned to one core (`taskset`); bot-internal compute in parentheses.

| Version | Change | Bench | Bench DNFs | Random (30) | Random DNFs | Worst tick | 03d9mf solo (laps) |
|---|---|---|---|---|---|---|---|
| old-bot (Python) | baseline, branch `old-bot` | 148.4 | 0/10 | 153.2 | 0/30 | 3.6 ms (0.75 ms) |
| new-bot v1 (C++) | min-curvature line, friction-circle speed profile, exact mu inference from physics inversion, tick-0 grip probe, hybrid boost, recovery | 155.8 | 0/10 | 160.8 | 0/30 | 13.4 ms (see note) |
| new-bot v2 (C++) | traffic: offset-line passing, follow distance, stay on own side when alongside | 155.8 | 0/10 | 160.8 | 0/30 | solo unchanged |
| new-bot v3 (C++) | setup grid: light body, wing 6, gearing 4.4 (was standard, 5, 4.2) | 156.0 | 0/10 | 161.1 | 0/30 | unchanged |
| new-bot v4 (C++) | traffic v2: stay on own side, predicted lateral motion, follow/closing-speed limits, yield when squeezed, no lateral moves in braking zones | 156.0 | 0/10 | 161.1 | 0/30 | unchanged |
| new-bot v5 (C++) | gravel grip probe: one saturating tick on first gravel contact gives exact gravel mu (was never learned, stuck at 0.55) | 157.4 | 0/10 | 162.9 | 0/30 | bot 0.7 ms | 155.79 (77.20, 76.70); was 160.02 (79.40, 78.90) |

Note: tick times above 3 ms come from process scheduling in the shared runner, not compute;
the bot's per-tick CPU time is well below 1 ms.

Multi-car v4 (3 copies + starters/python, 3 laps, seeds m1–m10): damage per own car 0.196 → 0.036, own DNFs 0/30, starter car undamaged (it ends "unfinished" because it is >30 s behind the winner).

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

## Setup grid (bench + 30 random seeds, soft tyres, hybrid 740 kJ unless noted)

| Setup | Bench | Random 30 | DNFs |
|---|---|---|---|
| light, wing 6, gearing 4.4 (chosen) | 156.02 | 161.06 | 0/40 |
| light, wing 5, 4.2, overboost 6 s | 156.04 | 160.83 | 0/40 |
| light, wing 5, 4.2 | 155.98 | 160.88 | 0/40 |
| standard, wing 5, 4.2, overboost 6 s | 155.92 | 160.72 | 0/40 |
| standard, wing 6, 4.4 | 155.79 | 160.91 | 0/40 |
| standard, wing 5, 4.2 (v2) | 155.77 | 160.76 | 0/40 |
| standard, battery 400 kJ | 155.94 | 155.90 | 1/40 |

## Rule change: rain (kit 9814e85)

| Version | Change | Rainy 50 tracks (total time) | Grass ticks | Damage | Dry bench / random |
|---|---|---|---|---|---|
| tuned (84fe4b8) | no rain model | 7314.8 s | 1,555 | 0.975 | 159.4 / 163.6 |
| rain v1 | grip = mu·(1 − rain·wetLoss); wetLoss learned from two measurements at different rain levels (one-tick brake probe), worst case until known; rain trend anticipated 3 s ahead | 7151.4 s (−2.2%) | 0 | 0.000 | 159.4 / 163.6 (unchanged) |

Tyres with rain (bench / random, 2 laps): soft 151.7 / 156.2, medium 150.3 / 154.9, wet 148.2 / 152.2 → keep soft.
Multi-car with rain (3 copies + starters/cpp, 3 laps, 12 seeds): avg time 237.9 → 229.6 s, 0/36 DNFs.
