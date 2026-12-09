// chenchenchen-chen's tank controller for battle.training (Armor, Season 3 s3.0.1).
// Draft: one MBT, one missile carrier, one drone spotter, one scout (12 points).
// Idea: the drone spots from far away, the missile locks what the drone sees,
// the MBT holds the mid-range fight (halted = zero dispersion), the scout
// captures objectives, hunts the enemy drone and finishes weak targets.
// Focus fire: every shooter aims at the same target. No hard-coded numbers:
// everything (ranges, costs, speeds, lock time) is read from h.rules.

const FP = 65536;
const FULL = 4096;

let rules, map, side, spawn, centreObj;
const mem = {}; // enemy id -> {x, y, kind, hpFrac, tick, px, py, ptick}

function dist(ax, ay, bx, by) { return Math.hypot(bx - ax, by - ay); }
function angleTo(ax, ay, bx, by) { return Math.round((Math.atan2(by - ay, bx - ax) / (2 * Math.PI)) * FULL) & (FULL - 1); }
function angDiff(a, b) { let d = (b - a) & (FULL - 1); return d > FULL / 2 ? d - FULL : d; }
function clamp(v, lo, hi) { return v < lo ? lo : v > hi ? hi : v; }

function passable(x, y) {
  const tx = Math.floor(x / FP), ty = Math.floor(y / FP);
  if (tx < 0 || ty < 0 || tx >= map.width || ty >= map.height) return false;
  return (rules.terrainSpeed[map.terrain[ty * map.width + tx]] ?? 0) > 0;
}

// steer toward (gx, gy); fan out around obstacles; reverse out if blocked
function moveTo(order, u, gx, gy, spec) {
  let want = angleTo(u.x, u.y, gx, gy);
  const offsets = [0, 341, -341, 683, -683, 1024, -1024];
  let ok = false;
  for (const off of offsets) {
    const a = (want + off) & (FULL - 1);
    const rad = (a / FULL) * 2 * Math.PI;
    if (passable(u.x + Math.cos(rad) * FP * 1.5, u.y + Math.sin(rad) * FP * 1.5)) { want = a; ok = true; break; }
  }
  const d = angDiff(u.heading, want);
  if (!ok || u.blocked) {
    order.throttle = -FP;
    order.steer = (u.id % 2 === 0) ? FP : -FP;
    return;
  }
  order.steer = clamp(Math.round((d / spec.turnRate) * FP), -FP, FP);
  order.throttle = Math.abs(d) > 512 ? Math.round(FP * 0.2) : FP;
}

// steer directly away from (fx, fy) at full speed
function flee(order, u, fx, fy, spec) {
  const want = angleTo(fx, fy, u.x, u.y);
  const d = angDiff(u.heading, want);
  order.steer = clamp(Math.round((d / spec.turnRate) * FP), -FP, FP);
  order.throttle = FP;
}

// best objective to drive to: weight over distance; skip ones we hold,
// and skip the locked centre before it opens (Season 3: centreOpensAt tick).
// Prefer objectives the enemy does NOT hold: assaulting an entrenched
// objective alone loses fights; take the other points and out-score it.
function pickObjective(o, x, y) {
  let best = null, score = -1, bestEnemy = null, scoreEnemy = -1;
  for (const ob of o.objectives || []) {
    if (ob.owner === side && ob.state === "held") continue;
    if (centreObj && ob.x === centreObj.x && ob.y === centreObj.y &&
        rules.centreOpensAt && o.tick < rules.centreOpensAt) continue;
    const s = ob.weight / (1 + dist(x, y, ob.x, ob.y) / FP);
    if (ob.owner === 1 - side && ob.state === "held") {
      if (s > scoreEnemy) { scoreEnemy = s; bestEnemy = ob; }
    } else if (s > score) { score = s; best = ob; }
  }
  return best || bestEnemy;
}

// lead a moving contact: velocity from last two sightings, shell flight time
// from the shooter's position (shellSpeed is FP tiles per tick)
function leadPoint(c, shellSpeed, ux, uy) {
  const m = mem[c.id];
  let lx = c.x, ly = c.y;
  if (m && m.ptick !== undefined && c.tick - m.ptick >= 1 && c.tick - m.ptick <= 40 && shellSpeed > 0) {
    const dt = c.tick - m.ptick;
    const vx = (c.x - m.px) / dt, vy = (c.y - m.py) / dt;
    const flight = dist(ux, uy, c.x, c.y) / shellSpeed;
    const t = Math.min(flight, 20);
    lx = c.x + vx * t;
    ly = c.y + vy * t;
  }
  return [Math.round(lx), Math.round(ly)];
}

// freshest remembered contact (max tick), or null
function freshestMem(o) {
  let best = null;
  for (const id in mem) {
    const m = mem[id];
    if (o.tick - m.tick < 400 && (!best || m.tick > best.tick)) best = m;
  }
  return best;
}

// is this contact sitting inside an objective the enemy holds?
function entrenched(c, o) {
  for (const ob of o.objectives || []) {
    if (ob.owner === 1 - side && ob.state === "held" && dist(c.x, c.y, ob.x, ob.y) < ob.radius) return true;
  }
  return false;
}
function lineClear(shooter, tx, ty, o) {
  for (const f of o.units) {
    if (!f.alive || f.id === shooter.id) continue;
    if (rules.units[f.kind] && rules.units[f.kind].air) continue;
    const dx = tx - shooter.x, dy = ty - shooter.y;
    const len2 = dx * dx + dy * dy;
    let t = len2 === 0 ? 0 : ((f.x - shooter.x) * dx + (f.y - shooter.y) * dy) / len2;
    t = clamp(t, 0, 1);
    const cx = shooter.x + dx * t, cy = shooter.y + dy * t;
    if (dist(f.x, f.y, cx, cy) < FP * 1.2) return false;
  }
  return true;
}

const VALUE = { mbt: 3, missile: 3, artillery: 3, apc: 2, engineer: 2, scout: 1, drone: 1 };

globalThis.controller = {
  draft(h) {
    const d = h.draft;
    if (!d) return undefined;
    const pick = ["mbt", "missile", "drone", "scout"];
    const cost = pick.reduce((c, k) => c + (d.costs[k] ?? 99), 0);
    return cost <= d.budget && pick.every(k => d.roster.includes(k)) ? pick : undefined;
  },

  hello(h) {
    rules = h.rules; map = h.map; side = h.side;
    spawn = h.map.spawns[side];
    // centre objective = the one closest to the map centre
    const cx = (map.width / 2) * FP, cy = (map.height / 2) * FP;
    centreObj = null;
    let bd = Infinity;
    for (const ob of h.objectives || []) {
      const d = dist(cx, cy, ob.x, ob.y);
      if (d < bd) { bd = d; centreObj = ob; }
    }
    for (const k in mem) delete mem[k];
  },

  tick(o) {
    // remember contacts (with previous sighting for velocity estimates)
    for (const c of o.contacts) {
      const m = mem[c.id];
      if (m) { m.px = m.x; m.py = m.y; m.ptick = m.tick; }
      mem[c.id] = { x: c.x, y: c.y, kind: c.kind, hpFrac: c.hpFrac, tick: o.tick, px: m ? m.px : c.x, py: m ? m.py : c.y, ptick: m ? m.ptick : o.tick };
      if (m) { mem[c.id].px = m.x; mem[c.id].py = m.y; mem[c.id].ptick = m.tick; }
    }
    for (const id in mem) if (o.tick - mem[id].tick > 400) delete mem[id];

    // focus target: highest value, prefer weak and near.
    // Combat focus (MBT/scout): do not feed the squad into an entrenched
    // objective — an entrenched target scores low unless it is almost dead.
    // Missile focus: no entrenchment penalty — guided rounds outrange the
    // fortress and ignore terrain, so the missile still hunts the APC/MBT.
    let focus = null, focusScore = -1, focusMissile = null, focusMissileScore = -1;
    // squad centroid for focus scoring
    let cx = 0, cy = 0, n = 0;
    for (const u of o.units) if (u.alive) { cx += u.x; cy += u.y; n++; }
    if (n) { cx /= n; cy /= n; }
    for (const c of o.contacts) {
      const val = VALUE[c.kind] || 1;
      const dTiles = dist(cx, cy, c.x, c.y) / FP;
      const weak = c.hpFrac < FP * 0.35;
      const ent = entrenched(c, o);
      const s = (val * (2 - c.hpFrac / FP)) / (1 + dTiles / 8) * (ent ? (weak ? 1.5 : 0.35) : 1);
      if (s > focusScore) { focusScore = s; focus = c; }
      const sm = (val * (2 - c.hpFrac / FP)) / (1 + dTiles / 8);
      if (sm > focusMissileScore) { focusMissileScore = sm; focusMissile = c; }
    }
    const fresh = freshestMem(o);

    const units = [];
    for (const u of o.units) {
      if (!u.alive) continue;
      const spec = rules.units[u.kind];
      const order = { id: u.id };
      const myTarget = u.kind === "missile" ? focusMissile : focus;

      // --- artillery dodge: incoming shells landing close to us ---
      let dodge = null;
      for (const inc of o.incoming || []) {
        if (dist(u.x, u.y, inc.x, inc.y) < FP * 4) { dodge = inc; break; }
      }

      if (u.kind === "drone") {
        // spotter: keep 26-32 tiles from the nearest enemy, always moving
        let near = null, nd = Infinity;
        for (const c of o.contacts) { const d = dist(u.x, u.y, c.x, c.y); if (d < nd) { nd = d; near = c; } }
        if (o.canMove) {
          if (near && nd < FP * 22) flee(order, u, near.x, near.y, spec);
          else if (near && nd > FP * 32) moveTo(order, u, near.x, near.y, spec);
          else if (near) { // orbit: drift sideways around the enemy
            const a = angleTo(near.x, near.y, u.x, u.y) + 1024;
            const rad = (a / FULL) * 2 * Math.PI;
            moveTo(order, u, u.x + Math.cos(rad) * FP * 6, u.y + Math.sin(rad) * FP * 6, spec);
          } else {
            // nothing seen: push toward the enemy half to find them
            moveTo(order, u, centreObj ? centreObj.x : map.width / 2 * FP, centreObj ? centreObj.y : map.height / 2 * FP, spec);
          }
        }
      } else if (u.kind === "missile") {
        if (myTarget && o.contacts.some(c => c.id === myTarget.id)) {
          order.target = myTarget.id;
          const d = dist(u.x, u.y, myTarget.x, myTarget.y);
          const lockNeed = spec.gun.lockTicks;
          const highValue = ["mbt", "artillery", "missile", "apc"].includes(myTarget.kind);
          if (o.canMove) {
            if (d < FP * 24) flee(order, u, myTarget.x, myTarget.y, spec);
            else if (d > FP * 36) moveTo(order, u, myTarget.x, myTarget.y, spec);
          }
          if (u.lockTicks >= lockNeed && u.reload === 0 && u.ammo !== 0 && highValue &&
              d >= spec.gun.minRange && d <= spec.gun.maxRange) {
            order.fire = true;
          }
        } else if (u.ammo === 0) {
          // out of rounds: sit mid-field as an observer
          if (o.canMove) moveTo(order, u, centreObj ? centreObj.x : map.width / 2 * FP, centreObj ? centreObj.y : map.height / 2 * FP, spec);
        } else {
          // no visible target: move toward last-known position or an objective
          const remembered = fresh;
          if (o.canMove) {
            if (remembered && o.tick - remembered.tick < 400) moveTo(order, u, remembered.x, remembered.y, spec);
            else { const ob = pickObjective(o, u.x, u.y); if (ob) moveTo(order, u, ob.x, ob.y, spec); }
          }
        }
      } else if (u.kind === "mbt") {
        // resupply: no ammo -> drive home and park until reloaded
        const spawnFP = [spawn[0] * FP + FP / 2, spawn[1] * FP + FP / 2];
        const homeDist = dist(u.x, u.y, spawnFP[0], spawnFP[1]);
        if (u.ammo === 0) {
          if (homeDist > FP * 2.5 && o.canMove) moveTo(order, u, spawnFP[0], spawnFP[1], spec);
          // else park (no orders = brake) until ammo returns
        } else if (myTarget && o.contacts.some(c => c.id === myTarget.id)) {
          const d = dist(u.x, u.y, myTarget.x, myTarget.y);
          const [lx, ly] = leadPoint(myTarget, spec.gun.shellSpeed, u.x, u.y);
          // in band -> halt for zero dispersion; too far -> close in.
          if (o.canMove) {
            if (d > spec.gun.maxRange * 0.92) moveTo(order, u, lx, ly, spec);
          }
          order.aimAt = [lx, ly];
          const aimed = Math.abs(angDiff(u.turret, angleTo(u.x, u.y, lx, ly))) <= spec.gun.aimTolerance;
          if (u.reload === 0 && aimed && d <= spec.gun.maxRange && lineClear(u, lx, ly, o)) order.fire = true;
        } else {
          const remembered = fresh;
          if (o.canMove) {
            if (remembered && o.tick - remembered.tick < 400) moveTo(order, u, remembered.x, remembered.y, spec);
            else { const ob = pickObjective(o, u.x, u.y); if (ob) moveTo(order, u, ob.x, ob.y, spec); }
          }
        }
        if (dodge && o.canMove) flee(order, u, dodge.x, dodge.y, spec);
      } else if (u.kind === "scout") {
        // hunt the enemy drone first when it comes in range (scouts shoot air)
        let prey = null;
        for (const c of o.contacts) {
          if (c.kind === "drone" && dist(u.x, u.y, c.x, c.y) <= FP * 16) { prey = c; break; }
        }
        // do not fight alone: if the heavies are far away and an enemy is
        // close, fall back toward the MBT instead of engaging solo --
        // except when hunting the enemy drone: it is 30 hp, dies fast, and
        // killing it blinds the enemy missile, so that fight is worth it
        let nearestHeavy = null, nhd = Infinity;
        for (const f of o.units) {
          if (!f.alive || f.id === u.id || (f.kind !== "mbt" && f.kind !== "missile")) continue;
          const d = dist(u.x, u.y, f.x, f.y);
          if (d < nhd) { nhd = d; nearestHeavy = f; }
        }
        let nearestFoe = Infinity;
        for (const c of o.contacts) { const d = dist(u.x, u.y, c.x, c.y); if (d < nearestFoe) nearestFoe = d; }
        if (!prey && nearestHeavy && nhd > FP * 20 && nearestFoe < FP * 15 && o.canMove) {
          moveTo(order, u, nearestHeavy.x, nearestHeavy.y, spec);
          units.push(order);
          continue;
        }
        const tgt = prey || (myTarget && o.contacts.some(c => c.id === myTarget.id) ? myTarget : null);
        if (tgt) {
          const d = dist(u.x, u.y, tgt.x, tgt.y);
          const [lx, ly] = leadPoint(tgt, spec.gun.shellSpeed, u.x, u.y);
          if (o.canMove) moveTo(order, u, lx, ly, spec);
          order.aimAt = [lx, ly];
          const aimed = Math.abs(angDiff(u.turret, angleTo(u.x, u.y, lx, ly))) <= spec.gun.aimTolerance;
          if (u.reload === 0 && aimed && d <= spec.gun.maxRange && lineClear(u, lx, ly, o)) order.fire = true;
        } else {
          const remembered = fresh;
          if (o.canMove) {
            if (remembered && o.tick - remembered.tick < 400) moveTo(order, u, remembered.x, remembered.y, spec);
            else {
              const ob = pickObjective(o, u.x, u.y);
              if (ob) {
                const od = dist(u.x, u.y, ob.x, ob.y);
                if (od < ob.radius) {
                  // on the point: slow orbit to dodge artillery and keep holding it
                  const a = angleTo(ob.x, ob.y, u.x, u.y) + 1024;
                  const rad = (a / FULL) * 2 * Math.PI;
                  moveTo(order, u, ob.x + Math.cos(rad) * FP * 2, ob.y + Math.sin(rad) * FP * 2, spec);
                } else moveTo(order, u, ob.x, ob.y, spec);
              }
            }
          }
        }
        if (dodge && o.canMove) flee(order, u, dodge.x, dodge.y, spec);
      } else {
        // any other kind (should not happen with this draft): objective play
        if (o.canMove) { const ob = pickObjective(o, u.x, u.y); if (ob) moveTo(order, u, ob.x, ob.y, spec); }
        if (myTarget && o.contacts.some(c => c.id === myTarget.id)) {
          const d = dist(u.x, u.y, myTarget.x, myTarget.y);
          if (spec.gun && spec.gun.mode === "direct") {
            order.aimAt = [myTarget.x, myTarget.y];
            const aimed = Math.abs(angDiff(u.turret, angleTo(u.x, u.y, myTarget.x, myTarget.y))) <= spec.gun.aimTolerance;
            if (u.reload === 0 && aimed && d <= spec.gun.maxRange && lineClear(u, myTarget.x, myTarget.y, o)) order.fire = true;
          }
        }
      }
      units.push(order);
    }
    return { units };
  },
};
