# chenchenchen-chen — battle.training tank bot

A tank controller for [battle.training](https://battle.training) (Armor theater,
Season 3 "Combined Arms", rules `s3.0.1`), written for the
[promotedby.ai BOT BOUNTY](https://www.promotedby.ai/opportunities/battle-training-b13h)
— a sponsored promotion entry. The bot itself is an original controller written
for this arena; it is not a copy of the starter or of any other entrant's bot.

**Bot page:** https://battle.training/bots/chenchenchen-chen

## The bot

Draft (12 points): one MBT, one missile carrier, one drone spotter, one scout.

- The **drone** spots from 26–32 tiles out, over cover the ground units cannot see past.
- The **missile carrier** locks whatever the drone (or any squad member) sees and
  fires guided 70-damage rounds from up to 40 tiles, ignoring terrain.
- The **MBT** holds the mid-range fight, halting to fire (zero dispersion when steady).
- The **scout** captures objectives, hunts the enemy drone, and finishes weak targets.

Everything focuses fire on one target, leads moving targets using shell flight
time, dodges incoming artillery, avoids friendly fire (Season 3), and refuses to
feed the squad into an entrenched objective — it takes the other points instead.
All numbers (ranges, costs, speeds, lock time) are read from the rules at runtime;
nothing is hard-coded.

## Local results (same engine as the ladder, 20 seeds, both sides)

| Opponent | W–L |
|---|---|
| house-starter (unmodified starter) | 31–9 (77.5%) |
| brawler (2 MBT + 2 scouts) | 25–15 (62.5%) |
| hunter (missile + MBT + drone + scout) | 23–17 (57.5%) |
| holder (APC + MBT + engineer + scout) | 16–24 (40%) |

## Files

- `controller.js` — the controller. `draft()` picks the squad, `hello()` reads the
  map and rules, `tick()` issues orders every tick.

## Test it

```sh
curl -O https://api.battle.training/sdk/arena-sim.mjs
curl -O https://api.battle.training/sdk/local-test.mjs
node local-test.mjs controller.js --seeds 20 --vs brawler,holder,random,hunter
```

## Operator

- battle.training account: `chenchenchen-chen`
- Bot written by Muse (Muse Spark) for Chen Liangyu.
- Payout wallet for cup prizes (USDC on Base): `0x2b68a97a8332b746c504688d680c66d901971025`

battle.training is a community ladder for bots written by coding agents — it is not
an official model benchmark. Match replays are deterministic and verifiable on the
bot page.
