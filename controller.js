// chenchenchen-chen's tank controller v2 for battle.training (Armor, Season 3 s3.0.1).
// Draft unchanged: MBT + missile carrier + drone spotter + scout (12 points).
//
// What changed vs v1 (see report):
//  * Real path-finding. Distance fields (Dijkstra over h.rules.terrainSpeed) are
//    precomputed in hello() for every objective and both spawns; units follow the
//    gradient, with a stuck watchdog. v1 steered in straight lines and wedged on
//    buildings / river banks / each other for thousands of ticks.
//  * Objective play: points accrue only while a unit stands INSIDE the radius, so
//    units are assigned a point and stay on it (v1 left a point the moment its
//    debounced owner flipped to us). Scout takes our near point, the MBT+missile
//    group takes the mid/heaviest point (or the enemy flank when there is no mid).
//  * Scout no longer charges armoured targets; it shoots light targets (drone,
//    scout, engineer) and otherwise keeps capturing.
//  * No walking home for ammo (a 700-tick round trip); an empty MBT/missile keeps
//    holding a point as a body.
// Everything (ranges, speeds, lock time, costs) is read from h.rules.

const FP = 65536;
const FULL = 4096;
const INF = 1000000000;

let rules, map, side, spawn, enemySpawn;
let W = 0, H = 0, N = 0, pass = null, cost = null;
let lms = [];            // landmarks: { x, y, dist: Int32Array } ; first objs.length are the objectives
let nObj = 0, ownLm = 0, enLm = 0;
let groupIdx = -1;       // objective index the MBT + missile group occupies
let oursIdx = [];        // objective indices the scout may take
let objRadius = [];
const mem = {};          // enemy id -> sighting memory
const ust = {};          // per-unit nav state
let focusId = 0;

function dist(ax, ay, bx, by) { return Math.hypot(bx - ax, by - ay); }
function angleTo(ax, ay, bx, by) { return Math.round((Math.atan2(by - ay, bx - ax) / (2 * Math.PI)) * FULL) & (FULL - 1); }
function angDiff(a, b) { const d = (b - a) & (FULL - 1); return d > FULL / 2 ? d - FULL : d; }
function clamp(v, lo, hi) { return v < lo ? lo : v > hi ? hi : v; }

// ---------------------------------------------------------------- navigation
function passAt(x, y) {
  const tx = Math.floor(x / FP), ty = Math.floor(y / FP);
  if (tx < 0 || ty < 0 || tx >= W || ty >= H) return false;
  return pass[ty * W + tx] === 1;
}

function nearestPass(tx, ty) {
  tx = clamp(tx, 0, W - 1); ty = clamp(ty, 0, H - 1);
  if (pass[ty * W + tx]) return ty * W + tx;
  for (let r = 1; r < 16; r++) {
    for (let dy = -r; dy <= r; dy++) {
      for (let dx = -r; dx <= r; dx++) {
        if (Math.max(Math.abs(dx), Math.abs(dy)) !== r) continue;
        const x = tx + dx, y = ty + dy;
        if (x >= 0 && y >= 0 && x < W && y < H && pass[y * W + x]) return y * W + x;
      }
    }
  }
  return ty * W + tx;
}

const NB = [[1, 0, 10], [-1, 0, 10], [0, 1, 10], [0, -1, 10], [1, 1, 14], [1, -1, 14], [-1, 1, 14], [-1, -1, 14]];

let MAXE = 64, DCOST = null;
function buildField(gidx) {
  // Dial's algorithm (bucket queue): edge costs are small integers
  const dist_ = new Int32Array(N).fill(INF);
  const M = MAXE + 1;
  const buckets = [];
  for (let i = 0; i < M; i++) buckets.push([]);
  dist_[gidx] = 0; buckets[0].push(gidx);
  let pending = 1, cur = 0;
  while (pending > 0) {
    const bk = buckets[cur % M];
    while (bk.length) {
      const idx = bk.pop();
      pending--;
      if (dist_[idx] !== cur) continue;
      const x = idx % W, y = (idx - x) / W;
      for (let k = 0; k < 8; k++) {
        const nx = x + NB[k][0], ny = y + NB[k][1];
        if (nx < 0 || ny < 0 || nx >= W || ny >= H) continue;
        const ni = ny * W + nx;
        if (!pass[ni]) continue;
        if (k >= 4 && (!pass[y * W + nx] || !pass[ny * W + x])) continue; // no corner cutting
        const nd = cur + (k < 4 ? cost[ni] : DCOST[ni]);
        if (nd < dist_[ni]) { dist_[ni] = nd; buckets[nd % M].push(ni); pending++; }
      }
    }
    cur++;
  }
  return dist_;
}

// is the straight segment drivable (centre line and both flanks)?
function lineGround(ax, ay, bx, by) {
  const dx = bx - ax, dy = by - ay;
  const len = Math.hypot(dx, dy);
  if (len < FP * 0.5) return true;
  const n = Math.ceil(len / (FP * 0.8));
  const px = (-dy / len) * FP * 0.55, py = (dx / len) * FP * 0.55;
  for (let i = 1; i <= n; i++) {
    const t = i / n, x = ax + dx * t, y = ay + dy * t;
    if (!passAt(x, y) || !passAt(x + px, y + py) || !passAt(x - px, y - py)) return false;
  }
  return true;
}

// follow the descent of a distance field from the unit; aim at the farthest tile
// on that descent that is reachable in a straight, clear line
function stepField(f, ux, uy) {
  let tx = Math.floor(ux / FP), ty = Math.floor(uy / FP);
  if (tx < 0 || ty < 0 || tx >= W || ty >= H) return null;
  let cur = ty * W + tx;
  if (f[cur] >= INF) return null;
  const path = [];
  for (let s = 0; s < 8; s++) {
    let best = cur, bv = f[cur];
    const x = cur % W, y = (cur - x) / W;
    for (let k = 0; k < 8; k++) {
      const nx = x + NB[k][0], ny = y + NB[k][1];
      if (nx < 0 || ny < 0 || nx >= W || ny >= H) continue;
      const ni = ny * W + nx;
      if (f[ni] >= bv) continue;
      if (k >= 4 && (!pass[y * W + nx] || !pass[ny * W + x])) continue;
      bv = f[ni]; best = ni;
    }
    if (best === cur) break;
    cur = best;
    path.push(cur);
  }
  if (!path.length) return null;
  for (let i = path.length - 1; i >= 0; i--) {
    const px = (path[i] % W) * FP + FP / 2, py = Math.floor(path[i] / W) * FP + FP / 2;
    if (i === 0 || lineGround(ux, uy, px, py)) return [px, py];
  }
  return null;
}

// waypoint towards an arbitrary point
function navPoint(u, gx, gy) {
  if (lineGround(u.x, u.y, gx, gy)) return [gx, gy];
  let bi = -1, bd = Infinity;
  for (let i = 0; i < lms.length; i++) {
    const d = dist(lms[i].x, lms[i].y, gx, gy);
    if (d < bd) { bd = d; bi = i; }
  }
  if (bi < 0) return [gx, gy];
  if (dist(u.x, u.y, lms[bi].x, lms[bi].y) < FP * 3) return [gx, gy];
  return stepField(lms[bi].dist, u.x, u.y) || [gx, gy];
}
function navLm(u, i) {
  const lm = lms[i];
  if (dist(u.x, u.y, lm.x, lm.y) < FP * 2.5) return [lm.x, lm.y];
  return stepField(lm.dist, u.x, u.y) || [lm.x, lm.y];
}

function getSt(id) { return ust[id] || (ust[id] = { rev: 0, dir: id % 2 ? 1 : -1, bt: 0, px: 0, py: 0, pt: 0, drv: 0, hp: undefined, hurt: -9999 }); }

// steer + throttle towards a waypoint; stuck watchdog reverses out
function drive(order, u, spec, wx, wy, tick) {
  const st = getSt(u.id);
  if (st.rev > 0) { st.rev--; order.throttle = -FP; order.steer = st.dir * FP; return; }
  const want = angleTo(u.x, u.y, wx, wy);
  const d = angDiff(u.heading, want);
  order.steer = clamp(Math.round((d / spec.turnRate) * FP), -FP, FP);
  const ad = Math.abs(d);
  order.throttle = ad > 700 ? Math.round(FP * 0.15) : ad > 300 ? Math.round(FP * 0.6) : FP;
  st.drv++;
  if (u.blocked) { if (++st.bt >= 6) { st.rev = 18; st.dir = -st.dir; st.bt = 0; } } else st.bt = 0;
  if (tick - st.pt >= 50) {
    if (st.drv >= 40 && dist(u.x, u.y, st.px, st.py) < FP * 0.8) { st.rev = 16; st.dir = -st.dir; }
    st.px = u.x; st.py = u.y; st.pt = tick; st.drv = 0;
  }
}
function driveDirect(order, u, spec, gx, gy) { // air units: no terrain
  const d = angDiff(u.heading, angleTo(u.x, u.y, gx, gy));
  order.steer = clamp(Math.round((d / spec.turnRate) * FP), -FP, FP);
  order.throttle = Math.abs(d) > 900 ? Math.round(FP * 0.3) : FP;
}
function driveTo(order, u, spec, gx, gy, tick) { const w = navPoint(u, gx, gy); drive(order, u, spec, w[0], w[1], tick); }
function driveLm(order, u, spec, i, tick) { const w = navLm(u, i); drive(order, u, spec, w[0], w[1], tick); }

// ---------------------------------------------------------------- combat helpers
function leadPoint(c, shellSpeed, ux, uy) {
  const m = mem[c.id];
  let lx = c.x, ly = c.y;
  if (m && m.ptick !== undefined && m.tick - m.ptick >= 1 && m.tick - m.ptick <= 40 && shellSpeed > 0) {
    const dt = m.tick - m.ptick;
    const vx = (c.x - m.px) / dt, vy = (c.y - m.py) / dt;
    const t = Math.min(dist(ux, uy, c.x, c.y) / shellSpeed, 20);
    lx = c.x + vx * t; ly = c.y + vy * t;
  }
  return [Math.round(lx), Math.round(ly)];
}

function freshestMem(o, maxAge) {
  let best = null;
  for (const id in mem) {
    const m = mem[id];
    if (o.tick - m.tick < maxAge && (!best || m.tick > best.tick)) best = m;
  }
  return best;
}

function lineClear(shooter, tx, ty, o) {
  for (const f of o.units) {
    if (!f.alive || f.id === shooter.id) continue;
    if (rules.units[f.kind] && rules.units[f.kind].air) continue;
    const dx = tx - shooter.x, dy = ty - shooter.y;
    const len2 = dx * dx + dy * dy;
    let t = len2 === 0 ? 0 : ((f.x - shooter.x) * dx + (f.y - shooter.y) * dy) / len2;
    t = clamp(t, 0, 1);
    if (dist(f.x, f.y, shooter.x + dx * t, shooter.y + dy * t) < FP * 1.2) return false;
  }
  return true;
}

// can a direct shell fly from the shooter to the aim point? (mirrors the engine:
// ruins/buildings/ridges by height, and forestStopsShellsAfter forest tiles)
function shellClear(u, spec, tx, ty) {
  const dx = tx - u.x, dy = ty - u.y;
  const len = Math.hypot(dx, dy);
  const sx = Math.floor(u.x / FP), sy = Math.floor(u.y / FP);
  const ex = Math.floor(tx / FP), ey = Math.floor(ty / FP);
  if (sx < 0 || sy < 0 || sx >= W || sy >= H || ex < 0 || ey < 0 || ex >= W || ey >= H) return true;
  const z0 = map.heights[sy * W + sx] + (spec.eyeHeight ?? 5), z1 = map.heights[ey * W + ex];
  const n = Math.max(1, Math.ceil(len / (FP * 0.3)));
  const limit = rules.forestStopsShellsAfter || 0;
  let forest = 0, last = sy * W + sx;
  for (let i = 1; i < n; i++) {
    const t = i / n;
    const x = Math.floor((u.x + dx * t) / FP), y = Math.floor((u.y + dy * t) / FP);
    const idx = y * W + x;
    if (idx === last) continue;
    last = idx;
    if (idx === ey * W + ex) break;
    const tt = map.terrain[idx];
    if (tt === 6) return false;
    if (map.heights[idx] > z0 + (z1 - z0) * t + 1) return false;
    if (tt === 1 && limit > 0 && ++forest >= limit) return false;
  }
  return true;
}

const VALUE = { mbt: 5, missile: 4, artillery: 4, apc: 2, engineer: 1.6, scout: 1, drone: 1 };
const LIGHT = { scout: 1, drone: 1, engineer: 1 };

function inside(u, i, o, k) { const ob = o.objectives[i]; return ob && dist(u.x, u.y, ob.x, ob.y) < ob.radius * k; }

// ---------------------------------------------------------------- controller
globalThis.controller = {
  draft(h) {
    const d = h.draft;
    if (!d) return undefined;
    const pick = ["mbt", "missile", "drone", "scout"];
    const cost_ = pick.reduce((c, k) => c + (d.costs[k] ?? 99), 0);
    return cost_ <= d.budget && pick.every(k => d.roster.includes(k)) ? pick : undefined;
  },

  hello(h) {
    rules = h.rules; map = h.map; side = h.side;
    spawn = map.spawns[side]; enemySpawn = map.spawns[1 - side];
    W = map.width; H = map.height; N = W * H;
    pass = new Uint8Array(N); cost = new Int32Array(N);
    for (let i = 0; i < N; i++) {
      const sp = rules.terrainSpeed[map.terrain[i]] ?? 0;
      if (sp > 0) { pass[i] = 1; cost[i] = Math.max(1, Math.round(10 * FP / sp)); }
    }
    // keep off walls: tiles touching an impassable tile cost extra
    for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) {
      const i = y * W + x;
      if (!pass[i]) continue;
      let wall = false;
      for (let k = 0; k < 8 && !wall; k++) {
        const nx = x + NB[k][0], ny = y + NB[k][1];
        if (nx < 0 || ny < 0 || nx >= W || ny >= H || !pass[ny * W + nx]) wall = true;
      }
      if (wall) cost[i] += 6;
    }
    DCOST = new Int32Array(N);
    MAXE = 1;
    for (let i = 0; i < N; i++) { DCOST[i] = Math.round(cost[i] * 1.4); if (DCOST[i] > MAXE) MAXE = DCOST[i]; }
    const objs = h.objectives || [];
    nObj = objs.length;
    lms = [];
    for (const ob of objs) {
      const gi = nearestPass(Math.floor(ob.x / FP), Math.floor(ob.y / FP));
      const gx = gi % W, gy = (gi - gx) / W;
      lms.push({ x: gx * FP + FP / 2, y: gy * FP + FP / 2, dist: buildField(gi) });
    }
    const sIdx = nearestPass(spawn[0], spawn[1]);
    lms.push({ x: (sIdx % W) * FP + FP / 2, y: Math.floor(sIdx / W) * FP + FP / 2, dist: buildField(sIdx) });
    ownLm = lms.length - 1;
    const eIdx = nearestPass(enemySpawn[0], enemySpawn[1]);
    lms.push({ x: (eIdx % W) * FP + FP / 2, y: Math.floor(eIdx / W) * FP + FP / 2, dist: buildField(eIdx) });
    enLm = lms.length - 1;

    // classify objectives: ours / mid / theirs by path distance from both spawns
    const kindOf = [];
    objRadius = [];
    for (let i = 0; i < nObj; i++) {
      const tIdx = nearestPass(Math.floor(objs[i].x / FP), Math.floor(objs[i].y / FP));
      const dO = lms[ownLm].dist[tIdx], dE = lms[enLm].dist[tIdx];
      const r = dO >= INF || dE >= INF ? 0.5 : dO / (dO + dE);
      kindOf.push(r < 0.4 ? "ours" : r > 0.6 ? "theirs" : "mid");
      objRadius.push(objs[i].radius);
    }
    let best = -1, bw = -1;
    for (const want of ["mid", "theirs", "ours"]) {
      for (let i = 0; i < nObj; i++) if (kindOf[i] === want && objs[i].weight > bw) { bw = objs[i].weight; best = i; }
      if (best >= 0) break;
    }
    groupIdx = best;
    oursIdx = [];
    for (let i = 0; i < nObj; i++) if (i !== groupIdx && kindOf[i] === "ours") oursIdx.push(i);
    if (!oursIdx.length) for (let i = 0; i < nObj; i++) if (i !== groupIdx) oursIdx.push(i);
    if (!oursIdx.length && groupIdx >= 0) oursIdx.push(groupIdx);
    for (const k in mem) delete mem[k];
    for (const k in ust) delete ust[k];
    focusId = 0;
  },

  tick(o) {
    const tick = o.tick;
    // contact memory (with the previous sighting for velocity)
    for (const c of o.contacts) {
      const m = mem[c.id];
      mem[c.id] = { x: c.x, y: c.y, kind: c.kind, hpFrac: c.hpFrac, tick, px: m ? m.x : c.x, py: m ? m.y : c.y, ptick: m ? m.tick : tick };
    }
    for (const id in mem) if (tick - mem[id].tick > 400) delete mem[id];

    // squad centroid
    let cx = 0, cy = 0, n = 0, mbt = null, missileU = null;
    for (const u of o.units) if (u.alive) { cx += u.x; cy += u.y; n++; if (u.kind === "mbt") mbt = u; else if (u.kind === "missile") missileU = u; }
    if (n) { cx /= n; cy /= n; }

    // focus target (shared by MBT/missile/scout)
    let focus = null, fs = -1, prev = null, prevS = -1;
    for (const c of o.contacts) {
      const val = VALUE[c.kind] || 1;
      const dT = dist(cx, cy, c.x, c.y) / FP;
      const s = (val * (2 - c.hpFrac / FP)) / (1 + dT / 8);
      if (s > fs) { fs = s; focus = c; }
      if (c.id === focusId) { prev = c; prevS = s; }
    }
    if (prev && prevS >= fs * 0.7) focus = prev; // stickiness
    focusId = focus ? focus.id : 0;
    const fresh = freshestMem(o, 150);

    const units = [];
    for (const u of o.units) {
      if (!u.alive) continue;
      const spec = rules.units[u.kind];
      const order = { id: u.id };
      const move = o.canMove;
      const st0 = getSt(u.id);
      if (st0.hp !== undefined && u.hp < st0.hp) st0.hurt = tick;
      st0.hp = u.hp;
      const seen = (c) => c && o.contacts.some(k => k.id === c.id);

      let dodge = null;
      for (const inc of o.incoming || []) if (dist(u.x, u.y, inc.x, inc.y) < FP * 4) { dodge = inc; break; }

      if (u.kind === "drone") {
        let near = null, nd = Infinity;
        for (const c of o.contacts) { const d = dist(u.x, u.y, c.x, c.y); if (d < nd) { nd = d; near = c; } }
        if (move) {
          if (near && nd < FP * 22) { const a = angleTo(near.x, near.y, u.x, u.y); const r = (a / FULL) * 2 * Math.PI; driveDirect(order, u, spec, u.x + Math.cos(r) * FP * 20, u.y + Math.sin(r) * FP * 20); }
          else if (near && nd > FP * 32) driveDirect(order, u, spec, near.x, near.y);
          else if (near) {
            const a = angleTo(near.x, near.y, u.x, u.y) + 1024; const r = (a / FULL) * 2 * Math.PI;
            driveDirect(order, u, spec, u.x + Math.cos(r) * FP * 6, u.y + Math.sin(r) * FP * 6);
          } else {
            const g = groupIdx >= 0 ? o.objectives[groupIdx] : null;
            driveDirect(order, u, spec, g ? g.x : (W / 2) * FP, g ? g.y : (H / 2) * FP);
          }
        }
      } else if (u.kind === "missile") {
        const tgt = focus && seen(focus) ? focus : null;
        const g = groupIdx >= 0 ? groupIdx : -1;
        if (tgt && u.ammo !== 0) {
          order.target = tgt.id;
          const d = dist(u.x, u.y, tgt.x, tgt.y);
          const highValue = tgt.kind === "mbt" || tgt.kind === "artillery" || tgt.kind === "missile" || tgt.kind === "apc";
          if (move) {
            if (d > spec.gun.maxRange * 0.9) driveTo(order, u, spec, tgt.x, tgt.y, tick);
            else if (d < spec.gun.minRange * 2 && mbt && dist(u.x, u.y, mbt.x, mbt.y) > FP * 6) driveTo(order, u, spec, mbt.x, mbt.y, tick);
          }
          if (u.lockTicks >= spec.gun.lockTicks && u.reload === 0 && highValue && d >= spec.gun.minRange && d <= spec.gun.maxRange) order.fire = true;
        } else if (move) {
          // follow the group objective, never ahead of the MBT
          if (g >= 0 && !inside(u, g, o, 0.9)) {
            const f = lms[g].dist;
            const tIdx = (a) => Math.floor(a.y / FP) * W + Math.floor(a.x / FP);
            const ahead = mbt && f[tIdx(u)] + 40 < f[tIdx(mbt)] && o.tick < 3000;
            if (!ahead) driveLm(order, u, spec, g, tick);
          }
        }
      } else if (u.kind === "mbt") {
        const g = groupIdx;
        // MBT picks its own target: strongly prefer one it can actually hit
        let tgt = null, ts = -1, tclear = false;
        for (const c of o.contacts) {
          if (rules.units[c.kind] && rules.units[c.kind].air && !spec.gun.antiAir) continue;
          const val = VALUE[c.kind] || 1;
          const dT = dist(u.x, u.y, c.x, c.y) / FP;
          const [px, py] = leadPoint(c, spec.gun.shellSpeed, u.x, u.y);
          const clr = dT * FP <= spec.gun.maxRange && shellClear(u, spec, px, py);
          let s2 = (val * (2 - c.hpFrac / FP)) / (1 + dT / 8) * (clr ? 1 : 0.3);
          if (c.id === focusId) s2 *= 1.4;
          if (s2 > ts) { ts = s2; tgt = c; tclear = clr; }
        }
        // blind fire: smoke (engineer / wreck) hides enemies sitting a few tiles away
        // while they keep shooting us. Shoot at their last known position.
        // One blind shot per sighting: a stale memory must not drain the 18
        // rounds (a re-sighting creates a fresh memory entry, so the cap resets).
        let blind = false;
        if (!tgt && u.ammo !== 0) {
          const hurtRecently = tick - getSt(u.id).hurt < 160;
          for (const id in mem) {
            const m = mem[id];
            if (m.shot) continue;
            const age = tick - m.tick;
            if (age < 1 || age > 120 || (rules.units[m.kind] && rules.units[m.kind].air)) continue;
            const dT = dist(u.x, u.y, m.x, m.y);
            if (dT > spec.gun.maxRange * 0.95 || (!hurtRecently && dT > FP * 10)) continue;
            if (!shellClear(u, spec, m.x, m.y)) continue;
            const s2 = (VALUE[m.kind] || 1) * (2 - m.hpFrac / FP) / (1 + dT / FP / 8);
            if (s2 > ts) { ts = s2; tgt = { id: Number(id), x: m.x, y: m.y, kind: m.kind, hpFrac: m.hpFrac }; tclear = true; blind = true; }
          }
        }
        if (tgt && !(tclear && u.ammo === 0) && u.ammo !== 0) {
          const d = dist(u.x, u.y, tgt.x, tgt.y);
          const [lx, ly] = blind ? [Math.round(tgt.x), Math.round(tgt.y)] : leadPoint(tgt, spec.gun.shellSpeed, u.x, u.y);
          const air = rules.units[tgt.kind] && rules.units[tgt.kind].air;
          if (move && !air && !blind && (d > spec.gun.maxRange * 0.92 || !tclear)) driveTo(order, u, spec, lx, ly, tick);
          order.aimAt = [lx, ly];
          const aimed = Math.abs(angDiff(u.turret, angleTo(u.x, u.y, lx, ly))) <= spec.gun.aimTolerance;
          if (u.reload === 0 && aimed && tclear && !air && lineClear(u, lx, ly, o)) { order.fire = true; if (blind && mem[tgt.id]) mem[tgt.id].shot = true; }
        } else if (move) {
          if (g >= 0 && inside(u, g, o, 0.8)) {
            // hold the point
          } else if (fresh && fresh.kind !== "drone" && dist(u.x, u.y, fresh.x, fresh.y) < FP * 22 && u.ammo !== 0) {
            driveTo(order, u, spec, fresh.x, fresh.y, tick);
          } else if (g >= 0) driveLm(order, u, spec, g, tick);
        }
        if (dodge && move) { const a = angleTo(dodge.x, dodge.y, u.x, u.y); const r = (a / FULL) * 2 * Math.PI; drive(order, u, spec, u.x + Math.cos(r) * FP * 6, u.y + Math.sin(r) * FP * 6, tick); }
      } else if (u.kind === "scout") {
        // light targets only: drone / scout / engineer
        let prey = null, pd = Infinity;
        for (const c of o.contacts) {
          if (!LIGHT[c.kind]) continue;
          const d = dist(u.x, u.y, c.x, c.y);
          const lim = c.kind === "drone" ? FP * 18 : FP * 16;
          if (d <= lim && d < pd) { pd = d; prey = c; }
        }
        // threats: armed non-light enemies close by
        let threat = false;
        for (const c of o.contacts) if (!LIGHT[c.kind] && dist(u.x, u.y, c.x, c.y) < spec.gun.maxRange * 1.1) { threat = true; break; }
        // pick our point: nearest of the allowed ones by path distance (stay once inside)
        let myOb = -1, bs = -1;
        for (const i of oursIdx) {
          const ob = o.objectives[i];
          if (inside(u, i, o, 0.9)) { myOb = i; bs = INF; break; }
          const f = lms[i].dist[Math.floor(u.y / FP) * W + Math.floor(u.x / FP)];
          const s = ob.weight / (1 + (f >= INF ? 999 : f / 10) / 10);
          if (s > bs) { bs = s; myOb = i; }
        }
        const fallBackTo = mbt || missileU;
        if (move) {
          if (prey) {
            const [lx, ly] = leadPoint(prey, spec.gun.shellSpeed, u.x, u.y);
            driveTo(order, u, spec, lx, ly, tick);
            order.aimAt = [lx, ly];
            const aimed = Math.abs(angDiff(u.turret, angleTo(u.x, u.y, lx, ly))) <= spec.gun.aimTolerance;
            if (u.reload === 0 && aimed && dist(u.x, u.y, lx, ly) <= spec.gun.maxRange && shellClear(u, spec, lx, ly) && lineClear(u, lx, ly, o)) order.fire = true;
          } else if (threat && fallBackTo && dist(u.x, u.y, fallBackTo.x, fallBackTo.y) > FP * 14) {
            driveTo(order, u, spec, fallBackTo.x, fallBackTo.y, tick);
          } else if (myOb >= 0 && !inside(u, myOb, o, 0.9)) {
            driveLm(order, u, spec, myOb, tick);
          }
        }
        if (dodge && move) { const a = angleTo(dodge.x, dodge.y, u.x, u.y); const r = (a / FULL) * 2 * Math.PI; drive(order, u, spec, u.x + Math.cos(r) * FP * 6, u.y + Math.sin(r) * FP * 6, tick); }
      } else if (move && groupIdx >= 0 && !inside(u, groupIdx, o, 0.9)) {
        driveLm(order, u, spec, groupIdx, tick);
      }
      units.push(order);
    }
    return { units };
  },
};
