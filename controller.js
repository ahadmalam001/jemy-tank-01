// jemy-tank-01 — Season 3 (s3.0.1) Armor controller
// Taktik: flow-field BFS dari tiap objektif (4-connected, hanya tile passable
// menurut h.rules.terrainSpeed > 0, jadi bangunan class 8 tidak pernah ditabrak),
// memory kontak, lead shot, jaga jarak tembak, APC pegang objektif, drone spotting.
const FP = 65536;
const FULL = 4096;
const DRAFT = ["mbt", "mbt", "scout", "drone"]; // 4+4+2+2 = 12

let rules, map, side, W, H, spawn, centre;
let objFields = [];   // BFS distance field per objective (Int32Array, -1 = unreachable)
let spawnField = null; // BFS distance field from own spawn (for ammo resupply trips)
let objTiles = [];    // objective tile coords
let mem = new Map();  // enemy id -> {x,y,heading,speed,kind,hpFrac,tick}
let perUnit = {};     // unit id -> {unstickUntil, lastX, lastY, lastMoveTick, lastSmoke, lastMine}
let lastSayTick = -999;

function dist(ax, ay, bx, by) { return Math.hypot(bx - ax, by - ay); }
function angleTo(ax, ay, bx, by) { return Math.round((Math.atan2(by - ay, bx - ax) / (2 * Math.PI)) * FULL) & (FULL - 1); }
function angDiff(a, b) { let d = (b - a) & (FULL - 1); return d > FULL / 2 ? d - FULL : d; }
function tilePassable(tx, ty) {
  if (tx < 0 || ty < 0 || tx >= W || ty >= H) return false;
  return (rules.terrainSpeed[map.terrain[ty * W + tx]] ?? 0) > 0;
}
function passableAt(x, y) { return tilePassable(Math.floor(x / FP), Math.floor(y / FP)); }

// BFS distance field from (tx,ty) over passable tiles, 4-connected.
function bfsField(tx, ty) {
  const field = new Int32Array(W * H).fill(-1);
  if (!tilePassable(tx, ty)) {
    // objective tile itself may be impassable (e.g. monument): start from nearest passable neighbour
    let found = false;
    for (let r = 1; r <= 4 && !found; r++) {
      for (let dy = -r; dy <= r && !found; dy++) for (let dx = -r; dx <= r && !found; dx++) {
        if (tilePassable(tx + dx, ty + dy)) { tx += dx; ty += dy; found = true; }
      }
    }
    if (!found) return field;
  }
  const q = new Int32Array(W * H);
  let qh = 0, qt = 0;
  const start = ty * W + tx;
  field[start] = 0; q[qt++] = start;
  while (qh < qt) {
    const cur = q[qh++], cx = cur % W, cy = (cur / W) | 0, d = field[cur] + 1;
    if (cx + 1 < W && field[cur + 1] < 0 && tilePassable(cx + 1, cy)) { field[cur + 1] = d; q[qt++] = cur + 1; }
    if (cx - 1 >= 0 && field[cur - 1] < 0 && tilePassable(cx - 1, cy)) { field[cur - 1] = d; q[qt++] = cur - 1; }
    if (cy + 1 < H && field[cur + W] < 0 && tilePassable(cx, cy + 1)) { field[cur + W] = d; q[qt++] = cur + W; }
    if (cy - 1 >= 0 && field[cur - W] < 0 && tilePassable(cx, cy - 1)) { field[cur - W] = d; q[qt++] = cur - W; }
  }
  return field;
}

// steer toward (tx,ty) with obstacle fan-out; returns {steer, throttle}
function steerTo(u, tx, ty, speedFrac) {
  const spec = rules.units[u.kind];
  let want = angleTo(u.x, u.y, tx, ty);
  const offsets = [0, 341, -341, 683, -683, 1024, -1024, 1365, -1365];
  let ok = false;
  for (const off of offsets) {
    const a = (want + off) & (FULL - 1);
    const rad = (a / FULL) * 2 * Math.PI;
    if (passableAt(u.x + Math.cos(rad) * FP * 1.5, u.y + Math.sin(rad) * FP * 1.5)) { want = a; ok = true; break; }
  }
  if (!ok) return { steer: FP, throttle: -FP }; // nowhere open ahead: back up turning
  const d = angDiff(u.heading, want);
  return {
    steer: Math.max(-FP, Math.min(FP, Math.round((d / spec.turnRate) * FP))),
    throttle: Math.abs(d) > 512 ? Math.round(FP * 0.25) : Math.round(FP * speedFrac),
  };
}

// follow a BFS distance field from the unit's tile
function followFieldArr(u, field, speedFrac) {
  const tx = Math.floor(u.x / FP), ty = Math.floor(u.y / FP);
  const cur = field[ty * W + tx];
  if (cur <= 0) return null; // at goal (0) or unreachable (-1)
  let bestD = cur, bx = -1, by = -1;
  const nb = [[1, 0], [-1, 0], [0, 1], [0, -1]];
  for (const [dx, dy] of nb) {
    const nx = tx + dx, ny = ty + dy;
    if (nx < 0 || ny < 0 || nx >= W || ny >= H) continue;
    const d = field[ny * W + nx];
    if (d >= 0 && d < bestD) { bestD = d; bx = nx; by = ny; }
  }
  if (bx < 0) return null;
  return steerTo(u, bx * FP + FP / 2, by * FP + FP / 2, speedFrac);
}
function followField(u, oi, speedFrac) { return followFieldArr(u, objFields[oi], speedFrac); }

// predicted position of a contact after t ticks (linear motion)
function predict(c, tTicks) {
  const rad = (c.heading / FULL) * 2 * Math.PI;
  return [Math.round(c.x + Math.cos(rad) * c.speed * tTicks), Math.round(c.y + Math.sin(rad) * c.speed * tTicks)];
}
// is a friendly ground unit in the firing lane shooter -> (px,py)?
function laneClear(shooter, px, py, myUnits) {
  for (const f of myUnits) {
    if (!f.alive || f.id === shooter.id || f.kind === "drone") continue;
    const dx = px - shooter.x, dy = py - shooter.y;
    const len2 = dx * dx + dy * dy;
    if (len2 === 0) continue;
    let t = ((f.x - shooter.x) * dx + (f.y - shooter.y) * dy) / len2;
    if (t <= 0.05 || t >= 0.95) continue;
    const cx = shooter.x + dx * t, cy = shooter.y + dy * t;
    if (dist(f.x, f.y, cx, cy) < 1.3 * FP) return false;
  }
  return true;
}

globalThis.controller = {
  draft(h) {
    const d = h.draft;
    if (!d) return undefined;
    const cost = DRAFT.reduce((c, k) => c + (d.costs[k] ?? 99), 0);
    return cost <= d.budget && DRAFT.every(k => d.roster.includes(k)) ? DRAFT.slice() : undefined;
  },

  hello(h) {
    rules = h.rules; map = h.map; side = h.side;
    W = map.width; H = map.height;
    spawn = h.map.spawns[side];
    centre = [Math.floor(W / 2) * FP + FP / 2, Math.floor(H / 2) * FP + FP / 2];
    objFields = []; objTiles = [];
    for (const o of h.objectives || []) {
      const tx = Math.floor(o.x / FP), ty = Math.floor(o.y / FP);
      objTiles.push([tx, ty]);
      objFields.push(bfsField(tx, ty));
    }
    spawnField = bfsField(spawn[0], spawn[1]);
    mem = new Map(); perUnit = {};
  },

  tick(o) {
    const tick = o.tick;
    const myUnits = o.units.filter(u => u.alive);
    // --- contact memory ---
    for (const c of o.contacts) {
      mem.set(c.id, { x: c.x, y: c.y, heading: c.heading, speed: c.speed, kind: c.kind, hpFrac: c.hpFrac, tick });
    }
    for (const [id, m] of mem) if (tick - m.tick > 400) mem.delete(id);

    // --- focus target: lowest hp among visible contacts, tie-break nearest to squad ---
    let focus = null, focusScore = Infinity;
    const cx0 = myUnits.length ? myUnits.reduce((s, u) => s + u.x, 0) / myUnits.length : centre[0];
    const cy0 = myUnits.length ? myUnits.reduce((s, u) => s + u.y, 0) / myUnits.length : centre[1];
    for (const c of o.contacts) {
      const prio = (c.kind === "mbt" || c.kind === "artillery" || c.kind === "missile") ? 0 : 0.15;
      const s = c.hpFrac / FP + prio + dist(c.x, c.y, cx0, cy0) / FP / 200;
      if (s < focusScore) { focusScore = s; focus = c; }
    }

    // --- objective assignment: greedy, claimed objectives penalised ---
    const claimed = new Set();
    const assign = {}; // unit id -> objective index
    const sortedUnits = myUnits.slice().sort((a, b) => {
      const rank = k => (k === "apc" ? 0 : k === "scout" ? 1 : k === "mbt" ? 2 : 3);
      return rank(a.kind) - rank(b.kind);
    });
    for (const u of sortedUnits) {
      let best = -1, bestS = -Infinity;
      for (let i = 0; i < (o.objectives || []).length; i++) {
        const ob = o.objectives[i];
        let w = ob.weight;
        // centre (heaviest) only opens at tick 500; don't walk there early
        if (w >= 4 && tick < 480) w = 0;
        if (w <= 0) continue;
        const tx = Math.floor(u.x / FP), ty = Math.floor(u.y / FP);
        const d = objFields[i] ? objFields[i][ty * W + tx] : -1;
        const dd = d >= 0 ? d : 999;
        let s = w / (1 + dd);
        if (claimed.has(i)) s *= 0.45;
        if (ob.owner === side && ob.state === "held") s *= 0.3;
        if (s > bestS) { bestS = s; best = i; }
      }
      if (best >= 0) { assign[u.id] = best; claimed.add(best); }
    }

    const orders = [];
    for (const u of o.units) {
      if (!u.alive) continue;
      const spec = rules.units[u.kind];
      const order = { id: u.id };
      const st = perUnit[u.id] || (perUnit[u.id] = { unstickUntil: -1, lastX: u.x, lastY: u.y, lastMoveTick: tick, lastSmoke: -9999, lastMine: -9999 });
      const oi = assign[u.id];
      const goalObj = oi !== undefined ? o.objectives[oi] : null;

      // --- dodge incoming artillery ---
      let flee = null;
      for (const inc of o.incoming || []) {
        if (dist(u.x, u.y, inc.x, inc.y) < 3.5 * FP) { flee = inc; break; }
      }
      if (flee && o.canMove) {
        const away = angleTo(flee.x, flee.y, u.x, u.y);
        const rad = (away / FULL) * 2 * Math.PI;
        const mv = steerTo(u, u.x + Math.cos(rad) * FP * 4, u.y + Math.sin(rad) * FP * 4, 1);
        order.steer = mv.steer; order.throttle = FP;
      } else if (o.canMove) {
        // --- unstick: if blocked, reverse + turn for a while ---
        if (u.blocked && tick > st.unstickUntil) st.unstickUntil = tick + 18;
        // --- MBT ammo resupply: low on rounds and no contact -> go home, park till restocked ---
        const lowAmmo = u.kind === "mbt" && (u.ammo ?? -1) >= 0 && u.ammo <= 4;
        const sx0 = spawn[0] * FP + FP / 2, sy0 = spawn[1] * FP + FP / 2;
        const atSpawn = dist(u.x, u.y, sx0, sy0) < 3.5 * FP;
        if (tick < st.unstickUntil) {
          order.throttle = -FP; order.steer = FP;
        } else if (lowAmmo && !focus) {
          if (atSpawn && (u.ammo ?? 0) < 16) { order.throttle = 0; }
          else { const mv = followFieldArr(u, spawnField, 1); if (mv) { order.steer = mv.steer; order.throttle = mv.throttle; } }
        } else if (u.kind === "drone") {
          // spotter: hover near focus area, keep ~20 tiles from nearest visible enemy
          let gx, gy;
          if (focus) { gx = focus.x; gy = focus.y; }
          else if (goalObj) { gx = goalObj.x; gy = goalObj.y; }
          else { gx = centre[0]; gy = centre[1]; }
          let dmin = Infinity, near = null;
          for (const c of o.contacts) { const d = dist(u.x, u.y, c.x, c.y); if (d < dmin) { dmin = d; near = c; } }
          if (near && dmin < 18 * FP) {
            const away = angleTo(near.x, near.y, u.x, u.y);
            const rad = (away / FULL) * 2 * Math.PI;
            const mv = steerTo(u, u.x + Math.cos(rad) * FP * 6, u.y + Math.sin(rad) * FP * 6, 1);
            order.steer = mv.steer; order.throttle = FP;
          } else if (focus || goalObj) {
            const d = dist(u.x, u.y, gx, gy);
            if (d > 6 * FP) { const mv = steerTo(u, gx, gy, 1); order.steer = mv.steer; order.throttle = mv.throttle; }
          }
        } else if (u.kind === "artillery") {
          // staging: ~14 tiles from spawn toward centre; retreat if enemy inside min range
          let threat = null, td = Infinity;
          for (const c of o.contacts) { const d = dist(u.x, u.y, c.x, c.y); if (d < td) { td = d; threat = c; } }
          const sx = spawn[0] * FP + FP / 2, sy = spawn[1] * FP + FP / 2;
          const dx = centre[0] - sx, dy = centre[1] - sy, dl = Math.hypot(dx, dy) || 1;
          const stageX = Math.round(sx + (dx / dl) * 14 * FP), stageY = Math.round(sy + (dy / dl) * 14 * FP);
          if (threat && td < 11 * FP) {
            const away = angleTo(threat.x, threat.y, u.x, u.y);
            const rad = (away / FULL) * 2 * Math.PI;
            const mv = steerTo(u, u.x + Math.cos(rad) * FP * 6, u.y + Math.sin(rad) * FP * 6, 1);
            order.steer = mv.steer; order.throttle = FP;
          } else if (dist(u.x, u.y, stageX, stageY) > 3 * FP) {
            const mv = steerTo(u, stageX, stageY, 0.8);
            order.steer = mv.steer; order.throttle = mv.throttle;
          }
        } else if (u.kind === "missile") {
          if (focus) {
            const d = dist(u.x, u.y, focus.x, focus.y);
            if (d > 30 * FP) { const mv = steerTo(u, focus.x, focus.y, 1); order.steer = mv.steer; order.throttle = mv.throttle; }
            else if (d < 12 * FP) {
              const away = angleTo(focus.x, focus.y, u.x, u.y);
              const rad = (away / FULL) * 2 * Math.PI;
              const mv = steerTo(u, u.x + Math.cos(rad) * FP * 4, u.y + Math.sin(rad) * FP * 4, 1);
              order.steer = mv.steer; order.throttle = mv.throttle;
            }
          } else if (oi !== undefined) {
            const mv = followField(u, oi, 0.9);
            if (mv) { order.steer = mv.steer; order.throttle = mv.throttle; }
          }
        } else if (u.kind === "engineer") {
          // escort nearest MBT, stay ~5 tiles behind it; smoke in combat, mine on objectives
          let mbt = null, md = Infinity;
          for (const f of myUnits) if (f.kind === "mbt") { const d = dist(u.x, u.y, f.x, f.y); if (d < md) { md = d; mbt = f; } }
          if (mbt && md > 6 * FP) { const mv = steerTo(u, mbt.x, mbt.y, 1); order.steer = mv.steer; order.throttle = mv.throttle; }
          else if (mbt && md < 3 * FP) { const mv = steerTo(u, mbt.x, mbt.y, 0.5); order.steer = mv.steer; order.throttle = -Math.round(FP * 0.4); }
          if (focus && u.charges && u.charges.smoke > 0 && tick - st.lastSmoke > 300) {
            const fd = dist(u.x, u.y, focus.x, focus.y);
            if (fd < 16 * FP) { order.ability = "smoke"; st.lastSmoke = tick; }
          }
          if (goalObj && u.charges && u.charges.mine > 0 && tick - st.lastMine > 900) {
            if (dist(u.x, u.y, goalObj.x, goalObj.y) < (goalObj.radius || 3 * FP) && !order.ability) {
              order.ability = "mine"; st.lastMine = tick;
            }
          }
        } else if (focus && (u.kind === "mbt" || u.kind === "scout" || u.kind === "apc")) {
          // --- combat range management ---
          const d = dist(u.x, u.y, focus.x, focus.y);
          const maxR = spec.gun.maxRange;
          if (u.kind === "mbt" && (u.ammo ?? -1) === 0) {
            // dry gun: still useful as an objective holder, not a chaser
            if (oi !== undefined) { const mv = followField(u, oi, 0.9); if (mv) { order.steer = mv.steer; order.throttle = mv.throttle; } }
          } else if (u.kind === "mbt") {
            if (d > 22 * FP) { const mv = steerTo(u, focus.x, focus.y, 1); order.steer = mv.steer; order.throttle = mv.throttle; }
            else if (d < 12 * FP) {
              const away = angleTo(focus.x, focus.y, u.x, u.y);
              const rad = (away / FULL) * 2 * Math.PI;
              const mv = steerTo(u, u.x + Math.cos(rad) * FP * 4, u.y + Math.sin(rad) * FP * 4, 1);
              order.steer = mv.steer; order.throttle = mv.throttle;
            }
            // else: halt in the 12-22 band and shoot
          } else if (u.kind === "scout") {
            // radial only: the scout gun rides the hull, so orbiting sideways never aims.
            // Advance / retreat / halt in the 9-14 band and shoot.
            if (d > 14 * FP) { const mv = steerTo(u, focus.x, focus.y, 1); order.steer = mv.steer; order.throttle = mv.throttle; }
            else if (d < 9 * FP) {
              const away = angleTo(focus.x, focus.y, u.x, u.y);
              const rad = (away / FULL) * 2 * Math.PI;
              const mv = steerTo(u, u.x + Math.cos(rad) * FP * 4, u.y + Math.sin(rad) * FP * 4, 1);
              order.steer = mv.steer; order.throttle = mv.throttle;
            }
            // else halt in band and shoot
          } else { // apc: hold ground, shoot
            if (d > maxR * 0.9) { const mv = steerTo(u, focus.x, focus.y, 0.8); order.steer = mv.steer; order.throttle = mv.throttle; }
          }
        } else if (oi !== undefined) {
          // no contact: drive to assigned objective via flow field
          const mv = followField(u, oi, u.kind === "scout" ? 1 : 0.9);
          if (mv) { order.steer = mv.steer; order.throttle = mv.throttle; }
          else if (goalObj) {
            // already at objective or unreachable: hold position
            order.throttle = 0;
          }
        }
      }

      // --- weapons ---
      if (spec.gun.mode === "direct" && focus) {
        const d = dist(u.x, u.y, focus.x, focus.y);
        const hasAmmo = (u.ammo ?? -1) !== 0;
        if (d <= spec.gun.maxRange && u.reload === 0 && hasAmmo) {
          const shell = spec.gun.shellSpeed || FP;
          const tF = d / shell;
          const [px, py] = predict(focus, tF);
          const aimed = Math.abs(angDiff(u.turret, angleTo(u.x, u.y, px, py))) <= spec.gun.aimTolerance;
          const hullAimed = u.kind === "scout"
            ? Math.abs(angDiff(u.heading, angleTo(u.x, u.y, px, py))) <= spec.gun.aimTolerance
            : true;
          // MBT: don't waste the 18 rounds on long moving shots
          const disciplined = u.kind !== "mbt" || d < 15 * FP || u.speed < 4000;
          if (aimed && hullAimed && disciplined && laneClear(u, px, py, myUnits)) {
            order.aimAt = [px, py];
            order.fire = [px, py];
          } else {
            order.aimAt = [px, py];
          }
        } else if (d <= spec.gun.maxRange) {
          const shell = spec.gun.shellSpeed || FP;
          const [px, py] = predict(focus, d / shell);
          order.aimAt = [px, py];
        }
      } else if (spec.gun.mode === "direct" && !focus && u.kind === "apc") {
        // APC on objective: pre-aim at nearest remembered enemy
        let bm = null, bd = Infinity;
        for (const m of mem.values()) { const d = dist(u.x, u.y, m.x, m.y); if (d < bd) { bd = d; bm = m; } }
        if (bm && bd <= spec.gun.maxRange) order.aimAt = [bm.x, bm.y];
      } else if (spec.gun.mode === "indirect") {
        // artillery: fire at fresh memory positions (or visible contacts)
        let tgt = focus ? { x: focus.x, y: focus.y, heading: focus.heading, speed: focus.speed, tick } : null;
        if (!tgt) {
          let bm = null, bd = Infinity;
          for (const m of mem.values()) { const d = dist(u.x, u.y, m.x, m.y); if (d < bd) { bd = d; bm = m; } }
          if (bm && tick - bm.tick < 160) tgt = bm;
        }
        if (tgt && u.reload === 0 && (u.ammo === undefined || u.ammo === -1 || u.ammo > 0)) {
          const d = dist(u.x, u.y, tgt.x, tgt.y);
          if (d >= spec.gun.minRange && d <= spec.gun.maxRange) {
            const flight = 40 + d / FP; // 2s + 1 tick/tile
            const [px, py] = predict(tgt, flight);
            order.fire = [px, py];
          }
        }
      } else if (u.kind === "missile" && focus) {
        order.target = focus.id;
        const d = dist(u.x, u.y, focus.x, focus.y);
        if (u.lockTarget === focus.id && u.reload === 0 && d >= spec.gun.minRange && d <= spec.gun.maxRange) {
          order.fire = true;
        }
      } else if (spec.gun.mode === "none" && spec.secondary && focus) {
        // engineer MG: fires straight ahead along hull
        const d = dist(u.x, u.y, focus.x, focus.y);
        if (u.reload2 === 0 && d <= spec.secondary.maxRange) {
          const mv = steerTo(u, focus.x, focus.y, 0.5);
          if (!order.throttle) { order.steer = mv.steer; order.throttle = mv.throttle; }
          order.fire = true;
        }
      }
      orders.push(order);
    }
    return { units: orders };
  },
};
