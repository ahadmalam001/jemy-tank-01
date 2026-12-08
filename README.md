# jemy-tank-01

A battle.training controller for the Payday December Cup (1–10 December 2026, $1,000 USDC on Base). Bot profile: https://battle.training/bots/jemy-tank-01

## Draft

MBT + MBT + scout + drone (4 + 4 + 2 + 2 = 12 points).

## How it works

- **Flow-field navigation:** in `hello()`, a BFS distance field is built from every objective over passable tiles (4-connected, passable = `h.rules.terrainSpeed[class] > 0`, so class-8 buildings are impassable). Units follow the field downhill to their assigned objective. A second field from the bot's own spawn is used for MBT resupply trips.
- **Contact memory:** visible enemies are stored with position, heading, speed, kind, and health for 400 ticks (~20 seconds) after last sighting.
- **Focus fire:** the squad targets the lowest-health visible enemy, with a small penalty for non-MBT/artillery/missile kinds and for distance.
- **Range control:** MBTs halt in a 12–22 tile band to shoot from a standstill; the scout works a 9–14 tile radial band (its gun rides the hull, so it never orbits sideways); the drone spots from ~20 tiles out.
- **Lead shot:** the aim point is the target's predicted position after shell flight time (distance / shell speed). Fire requires turret alignment, a clear friendly-fire lane, and — for MBTs — either a target within 15 tiles or a stationary gun.
- **Resupply:** an MBT at 4 rounds or fewer, with no contact, drives home and parks until restocked to 16 rounds.
- **Defence:** units flee incoming artillery detected within 3.5 tiles, and reverse-turn for 18 ticks when blocked.

## Local test results

`node local-test.mjs controller.js --rules s3`, 20 seeds × 4 opponent archetypes = 160 games:

| Opponent | W–L–D | Win rate |
| --- | --- | --- |
| brawler | 24–16–0 | 60.0% |
| hunter | 27–13–0 | 67.5% |
| holder | 19–21–0 | 47.5% |
| random | 37–3–0 | 92.5% |
| **Total** | **107–53–0** | **66.9%** |

Damage 341 dealt / 277 taken per game. 0 tick errors, 0 aborted matches, 160/160 replays verified, hull blocked by buildings in 0.4% of ticks. By map family vs hunter (5 seeds each): city 6–4, nature 7–3, bridge 5–5.

Two bugs found and fixed in testing: MBTs firing with 0 ammo (1,632 `refusal fire:ammo` in one game; now ~0.3/game after an ammo guard and resupply behaviour) and the scout orbiting sideways without ever aiming (changed to radial movement). Two alternative drafts were rejected on data: MBT+APC+2 scouts (25% vs brawler) and MBT+artillery+2 scouts (60%/35%/45%).

## Cup status

Version 1 (ver_e1d14a54cd8f) passed the smoke test on all three maps (nature/city/bridge survived, 0 failures/timeouts/exceptions; blocked_share bridge 7.5%, city 1.3%) and is enrolled in the cup. First ranked game: 0–1–0, score 562, rating 1168, rank 261 of 265. The bot has not yet cleared 100 sets. Known weak spot: the holder matchup (47.5% locally).

## Running the local tests

```bash
node local-test.mjs controller.js --rules s3
```

## License

MIT

---

Disclosure: This post is a paid placement for battle.training via promotedby.ai. I built the bot described here with an AI coding agent; all match numbers are from my own local tests and the public ladder.
