// vibra-fieldnotes — an original battle.training Armor controller (Season 3).
//
// Design notes (written from the controller API + local simulator results,
// not copied from the starter):
//  * hello() precomputes a Dijkstra distance field from every objective over
//    passable tiles (cost = 1 / terrainSpeed, so roads are cheap and forest
//    is dear). Movement is gradient descent on that field, which routes hulls
//    through fords/bridges and around buildings instead of steering blindly
//    into them and relying on the `blocked` flag.
//  * The squad splits its objectives instead of stacking: the heaviest point
//    gets the MBTs, flank points get the fast hulls, and assignments are
//    re-scored every tick from the distance fields (real path distance, not
//    straight-line distance).
//  * Fire discipline: Season 3 guns spread while the hull moves and are exact
//    when halted, and MBT ammunition is finite. A hull whose gun is loaded
//    and whose target is in range stops, lets the turret settle, and only
//    then fires; it drives while the gun reloads. Shots are held when the
//    line of fire crosses a friendly hull (friendly fire) or too much forest.
//  * Focus fire with memory: contacts are remembered with a velocity estimate
//    for 6 s, shots lead the target, and the whole squad prefers the same
//    wounded / high-threat enemy (artillery and missile carriers first).
//  * The drone is a spotter, not a fighter: it orbits ahead of the squad at
//    sensor range, keeps away from anti-air hulls, and never tries to capture
//    (drones cannot hold points in Season 3).
//  * Artillery warnings (obs.incoming) make ground hulls sidestep; a hull
//    under 25% hp falls back toward its own spawn instead of feeding a kill.

const FP = 65536;
const FULL = 4096;

let rules, map, side, objectives0, fields, spawnTile, tickNo = 0, costs = null;
const memory = new Map(); // enemy id -> {kind,x,y,vx,vy,seen,hpFrac}
const assignments = new Map(); // unit id -> objective index

function dist(ax, ay, bx, by) { return Math.hypot(bx - ax, by - ay); }
function angleTo(ax, ay, bx, by) {
  return Math.round((Math.atan2(by - ay, bx - ax) / (2 * Math.PI)) * FULL) & (FULL - 1);
}
function angDiff(a, b) { const d = (b - a) & (FULL - 1); return d > FULL / 2 ? d - FULL : d; }
function tileOf(x, y) { return [Math.floor(x / FP), Math.floor(y / FP)]; }
function passableTile(tx, ty) {
  if (tx < 0 || ty < 0 || tx >= map.width || ty >= map.height) return false;
  return (rules.terrainSpeed[map.terrain[ty * map.width + tx]] ?? 0) > 0;
}

// Dijkstra from one objective over passable tiles. terrainSpeed is Q16.16
// (65536 = 1.0); integer tile costs (road 4, plain 6, ford 10, forest 12)
// keep this fast enough for the hello() budget with typed-array heap.
function tileCost(cls) {
  const speed = (rules.terrainSpeed[cls] ?? 0) / FP;
  if (speed <= 0) return 0;
  return Math.max(3, Math.min(30, Math.round(6 / speed)));
}
function distanceField(ox, oy) {
  const W = map.width, H = map.height, N = W * H;
  const field = new Int32Array(N).fill(1e9);
  const heapD = new Int32Array(N * 2), heapI = new Int32Array(N * 2);
  let heapN = 0;
  const push = (d, i) => {
    let c = heapN++; heapD[c] = d; heapI[c] = i;
    while (c > 0) { const p = (c - 1) >> 1; if (heapD[p] <= heapD[c]) break;
      const td = heapD[p]; heapD[p] = heapD[c]; heapD[c] = td;
      const ti = heapI[p]; heapI[p] = heapI[c]; heapI[c] = ti; c = p; }
  };
  const [sx, sy] = tileOf(ox, oy);
  for (let dy = -2; dy <= 2; dy++) for (let dx = -2; dx <= 2; dx++) {
    const tx = sx + dx, ty = sy + dy;
    if (passableTile(tx, ty)) { const i = ty * W + tx; field[i] = (Math.abs(dx) + Math.abs(dy)) * 6; push(field[i], i); }
  }
  while (heapN > 0) {
    const d = heapD[0], i = heapI[0];
    heapN--;
    if (heapN > 0) {
      heapD[0] = heapD[heapN]; heapI[0] = heapI[heapN];
      let c = 0;
      for (;;) { const l = 2 * c + 1, r = l + 1; let m = c;
        if (l < heapN && heapD[l] < heapD[m]) m = l;
        if (r < heapN && heapD[r] < heapD[m]) m = r;
        if (m === c) break;
        const td = heapD[m]; heapD[m] = heapD[c]; heapD[c] = td;
        const ti = heapI[m]; heapI[m] = heapI[c]; heapI[c] = ti; c = m; }
    }
    if (d > field[i]) continue;
    const tx = i % W, ty = (i / W) | 0;
    if (tx + 1 < W) relax(i + 1);
    if (tx > 0) relax(i - 1);
    if (ty + 1 < H) relax(i + W);
    if (ty > 0) relax(i - W);
    function relax(ni) {
      const cost = costs[ni];
      if (!cost) return;
      const nd = d + cost;
      if (nd < field[ni]) { field[ni] = nd; push(nd, ni); }
    }
  }
  return field;
}

function fieldAt(field, x, y) {
  const [tx, ty] = tileOf(x, y);
  if (tx < 0 || ty < 0 || tx >= map.width || ty >= map.height) return Infinity;
  const v = field[ty * map.width + tx]; return v >= 1e9 ? Infinity : v / 6;
}

// Next waypoint: the neighbouring tile (8-way, diagonals only when both
// orthogonal neighbours are passable, so we never clip building corners)
// with the lowest field value, looked at from a point slightly ahead.
function waypoint(field, u) {
  const [tx, ty] = tileOf(u.x, u.y);
  let best = null, bestVal = fieldAt(field, u.x, u.y);
  for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) {
    if (!dx && !dy) continue;
    const nx = tx + dx, ny = ty + dy;
    if (!passableTile(nx, ny)) continue;
    if (dx && dy && (!passableTile(tx + dx, ty) || !passableTile(tx, ty + dy))) continue;
    const v = field[ny * map.width + nx];
    if (v / 6 < bestVal - 0.01) { bestVal = v / 6; best = [(nx + 0.5) * FP, (ny + 0.5) * FP]; }
  }
  return best;
}

function steerToward(order, u, gx, gy, speedFrac) {
  const want = angleTo(u.x, u.y, gx, gy);
  const spec = rules.units[u.kind];
  const d = angDiff(u.heading, want);
  order.steer = Math.max(-FP, Math.min(FP, Math.round((d / Math.max(spec.turnRate, 1)) * FP)));
  const align = Math.cos((d / FULL) * 2 * Math.PI);
  order.throttle = Math.round(FP * speedFrac * Math.max(0.15, align));
  if (u.blocked) { order.throttle = -Math.round(FP * 0.6); order.steer = FP; }
}

const THREAT = { artillery: 5, missile: 5, mbt: 4, apc: 3, engineer: 2, scout: 2, drone: 1 };

function updateMemory(o) {
  for (const c of o.contacts) {
    const prev = memory.get(c.id);
    let vx = 0, vy = 0;
    if (prev && tickNo > prev.seen) {
      const dt = tickNo - prev.seen;
      vx = (c.x - prev.x) / dt; vy = (c.y - prev.y) / dt;
      // cap at the kind's top speed so a re-acquired contact cannot teleport
      const maxV = (rules.units[c.kind]?.maxSpeed ?? FP) * 1.2;
      const sp = Math.hypot(vx, vy);
      if (sp > maxV) { vx *= maxV / sp; vy *= maxV / sp; }
    }
    memory.set(c.id, { id: c.id, kind: c.kind, x: c.x, y: c.y, vx, vy, seen: tickNo, hpFrac: c.hpFrac });
  }
  for (const [id, m] of memory) if (tickNo - m.seen > 120) memory.delete(id);
}

// One shared focus target: wounded and dangerous first, then nearest to the
// squad centroid. Only contacts seen in the last 2 s count for firing.
function pickFocus(units) {
  let cx = 0, cy = 0, n = 0;
  for (const u of units) if (u.alive && u.kind !== "drone") { cx += u.x; cy += u.y; n++; }
  if (!n) return null;
  cx /= n; cy /= n;
  let best = null, bestScore = -Infinity;
  for (const m of memory.values()) {
    if (tickNo - m.seen > 40) continue;
    const dTiles = dist(cx, cy, m.x, m.y) / FP;
    const score = (THREAT[m.kind] ?? 2) * 14 + (1 - m.hpFrac / FP) * 30 - dTiles * 0.7;
    if (score > bestScore) { bestScore = score; best = m; }
  }
  return best;
}

// True when a direct shot from u to (tx,ty) would cross a friendly hull or
// more forest than a shell survives. Sampled every half tile; cheap enough
// for five hulls.
function laneBlocked(u, tx, ty, units) {
  const d = dist(u.x, u.y, tx, ty);
  const steps = Math.max(1, Math.floor(d / (FP / 2)));
  let forest = 0;
  for (let i = 2; i < steps; i++) {
    const x = u.x + ((tx - u.x) * i) / steps, y = u.y + ((ty - u.y) * i) / steps;
    const [ttx, tty] = tileOf(x, y);
    if (ttx < 0 || tty < 0 || ttx >= map.width || tty >= map.height) return true;
    const cls = map.terrain[tty * map.width + ttx];
    if (cls === 8 || cls === 6) return true; // building / ruin wall
    if (cls === 1 && ++forest > 7) return true;
    for (const f of units) {
      if (!f.alive || f.id === u.id || f.kind === "drone") continue;
      if (dist(x, y, f.x, f.y) < FP * 0.9) return true;
    }
  }
  return false;
}

globalThis.controller = {
  draft(h) {
    const d = h.draft;
    if (!d) return undefined;
    // Two MBTs are the killing power; the scout is anti-air + flank capture;
    // the drone spots over ridges/smoke so the MBTs shoot first.
    const pick = ["mbt", "mbt", "scout", "drone"];
    const cost = pick.reduce((c, k) => c + (d.costs[k] ?? 99), 0);
    return cost <= d.budget && pick.every(k => d.roster.includes(k)) ? pick : undefined;
  },

  hello(h) {
    rules = h.rules; map = h.map; side = h.side;
    objectives0 = h.objectives || [];
    costs = new Uint8Array(map.width * map.height);
    for (let i = 0; i < costs.length; i++) costs[i] = tileCost(map.terrain[i]);
    fields = objectives0.map(o => distanceField(o.x, o.y));
    const s = map.spawns[side];
    spawnTile = [s[0] * FP, s[1] * FP];
    memory.clear(); assignments.clear(); tickNo = 0;
  },

  tick(o) {
    tickNo = o.tick;
    updateMemory(o);
    const focus = pickFocus(o.units);
    const orders = [];

    // Objective assignment: score by weight per path-distance, but give the
    // second hull a discount on a point a teammate already covers so the
    // squad spreads over flank + centre instead of stacking one point.
    const ground = o.units.filter(u => u.alive && u.kind !== "drone");
    const covered = new Map();
    const sorted = [...ground].sort((a, b) =>
      (b.kind === "mbt") - (a.kind === "mbt") || a.id - b.id);
    for (const u of sorted) {
      let bestIdx = -1, bestScore = -Infinity;
      objectives0.forEach((obj, idx) => {
        const live = o.objectives[idx];
        if (live && live.owner === side && live.state === "held" && (covered.get(idx) ?? 0) >= 2) return;
        const path = fieldAt(fields[idx], u.x, u.y);
        if (!isFinite(path)) return;
        let score = (obj.weight * 26) / (6 + path);
        if (u.kind === "scout") score *= 1 + obj.weight * 0.12; // fast hull, far points
        if ((covered.get(idx) ?? 0) >= 1) score *= 0.85;
        if ((covered.get(idx) ?? 0) >= 2) score *= 0.45;
        // centre opens late in Season 3; do not camp a locked point early
        if (rules.objectives?.centreOpensAt && o.tick < rules.objectives.centreOpensAt && obj.weight >= 3) score *= 0.9;
        if (score > bestScore) { bestScore = score; bestIdx = idx; }
      });
      if (bestIdx >= 0) {
        assignments.set(u.id, bestIdx);
        covered.set(bestIdx, (covered.get(bestIdx) ?? 0) + 1);
      }
    }

    for (const u of o.units) {
      if (!u.alive) continue;
      const spec = rules.units[u.kind];
      const order = { id: u.id };
      const gun = spec.gun;

      // --- target for this hull: focus if in reach, else nearest seen ---
      let target = null, targetDist = Infinity;
      const consider = (m) => {
        if (tickNo - m.seen > 40) return;
        if (u.kind === "mbt" && m.kind === "drone") return; // flat gun passes under
        const d = dist(u.x, u.y, m.x, m.y);
        if (d < targetDist) { targetDist = d; target = m; }
      };
      if (focus && !(u.kind === "mbt" && focus.kind === "drone")) {
        target = focus; targetDist = dist(u.x, u.y, focus.x, focus.y);
        if (targetDist > gun.maxRange * 1.6) { target = null; targetDist = Infinity; }
      }
      if (!target) for (const m of memory.values()) consider(m);

      // lead the target by shell flight time
      let aimX = 0, aimY = 0;
      if (target) {
        const flight = gun.shellSpeed ? targetDist / gun.shellSpeed : 0;
        const age = tickNo - target.seen;
        aimX = Math.round(target.x + target.vx * (age + flight));
        aimY = Math.round(target.y + target.vy * (age + flight));
      }

      // --- movement ---
      const hpFrac = u.hp / u.maxHp;
      const incoming = (o.incoming || []).find(s => dist(u.x, u.y, s.x, s.y) < FP * 4 && s.ticks <= 25);
      let goal = null, speedFrac = 1;

      if (u.kind === "drone") {
        // orbit a point ahead of the squad toward the enemy half; stay out of
        // anti-air reach of any seen scout/apc
        const idx = assignments.get(ground[0]?.id) ?? 0;
        const obj = objectives0[idx] || { x: map.width * FP / 2, y: map.height * FP / 2 };
        const ang = o.tick / 140 + u.id;
        goal = [obj.x + Math.cos(ang) * FP * 16, obj.y + Math.sin(ang) * FP * 16];
        for (const m of memory.values()) {
          if ((m.kind === "scout" || m.kind === "apc") && dist(u.x, u.y, m.x, m.y) < FP * 20) {
            goal = [u.x * 2 - m.x, u.y * 2 - m.y];
          }
        }
        if (goal && o.canMove) steerToward(order, u, goal[0], goal[1], 1);
        orders.push(order);
        continue;
      }

      if (incoming && o.canMove) {
        // sidestep perpendicular to the incoming shell's bearing from us
        const a = angleTo(incoming.x, incoming.y, u.x, u.y) + FULL / 4;
        const rad = (a / FULL) * 2 * Math.PI;
        steerToward(order, u, u.x + Math.cos(rad) * FP * 6, u.y + Math.sin(rad) * FP * 6, 1);
      } else if (hpFrac < 0.25 && target && targetDist < FP * 22 && o.canMove) {
        // preserve the hull: fall back toward spawn, gun still facing out
        const idx = assignments.get(u.id);
        const wp = idx !== undefined ? waypoint(fields[idx], u) : null;
        steerToward(order, u, spawnTile[0], spawnTile[1], 1);
        if (wp && dist(u.x, u.y, objectives0[idx].x, objectives0[idx].y) < objectives0[idx].radius) {
          order.throttle = 0; // already scoring; do not abandon the point
        }
      } else {
        const idx = assignments.get(u.id);
        if (idx !== undefined) {
          const obj = objectives0[idx];
          const dObj = dist(u.x, u.y, obj.x, obj.y);
          const onPoint = dObj < obj.radius * 0.8;
          if (!onPoint) goal = waypoint(fields[idx], u) || [obj.x, obj.y];
          else if (target && targetDist > gun.maxRange) {
            // hold the point but edge toward the fight inside the radius
            goal = [obj.x + (target.x - obj.x) * 0.3, obj.y + (target.y - obj.y) * 0.3];
            speedFrac = 0.5;
          }
        }
        // range keeping: close to preferred range, back off if point-blank
        if (target && gun.mode === "direct") {
          const pref = gun.maxRange * (u.kind === "scout" ? 0.72 : 0.8);
          if (targetDist > pref && targetDist < gun.maxRange * 1.5 && !goal) goal = [aimX, aimY];
          if (targetDist < gun.maxRange * 0.32 && u.kind === "mbt") {
            goal = [u.x * 2 - target.x, u.y * 2 - target.y];
            speedFrac = 0.7;
          }
        }
        // halt-to-fire: loaded gun + target in range = stop for a true shot
        const readyToFire = target && gun.mode === "direct" && u.reload === 0 && u.ammo !== 0 &&
          targetDist <= gun.maxRange * 0.98 && targetDist >= (gun.minRange ?? 0);
        if (readyToFire) {
          order.throttle = 0;
          order.steer = 0;
        } else if (goal && o.canMove) {
          steerToward(order, u, goal[0], goal[1], speedFrac);
        }
      }

      // --- weapons ---
      if (target && gun.mode === "direct") {
        order.aimAt = [aimX, aimY];
        const aimed = Math.abs(angDiff(u.turret, angleTo(u.x, u.y, aimX, aimY))) <= gun.aimTolerance;
        const hullStill = Math.abs(u.speed) < (spec.maxSpeed ?? FP) * 0.25;
        if (u.reload === 0 && u.ammo !== 0 && aimed && targetDist <= gun.maxRange &&
            (hullStill || targetDist < gun.maxRange * 0.45) &&
            !laneBlocked(u, aimX, aimY, o.units)) {
          order.fire = true;
        }
      } else if (target && spec.secondary && u.reload2 === 0 &&
                 targetDist <= spec.secondary.maxRange) {
        order.fire = true;
      }
      orders.push(order);
    }
    return { units: orders };
  },
};
