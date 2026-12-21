(() => {
  "use strict";

  const FP = 65536;
  const TURN = 4096;
  const TAU = Math.PI * 2;
  let rules;
  let map;
  let side;
  let points;
  let home;
  let flank;
  let main;
  let fields;
  let speedTiles;
  let captureUnit;

  function pointDistance(a, b) {
    return Math.hypot(a.x - b.x, a.y - b.y);
  }

  function heading(x, y) {
    return (Math.round(Math.atan2(y, x) * TURN / TAU) + TURN) % TURN;
  }

  function angularError(target, origin) {
    return ((target - origin + TURN + TURN / 2) % TURN) - TURN / 2;
  }

  function tileOf(x, y) {
    const col = Math.max(0, Math.min(map.width - 1, Math.floor(x / FP)));
    const row = Math.max(0, Math.min(map.height - 1, Math.floor(y / FP)));
    return row * map.width + col;
  }

  function flow(goal) {
    const count = map.width * map.height;
    const distances = new Int16Array(count).fill(-1);
    const queue = new Int32Array(count);
    let head = 0;
    let tail = 0;
    const target = tileOf(goal.x, goal.y);
    const goalCol = target % map.width;
    const goalRow = Math.floor(target / map.width);
    for (let dy = -2; dy <= 2; dy++) {
      for (let dx = -2; dx <= 2; dx++) {
        const col = goalCol + dx;
        const row = goalRow + dy;
        if (col < 0 || col >= map.width || row < 0 || row >= map.height) continue;
        const idx = row * map.width + col;
        const x = (col + 0.5) * FP;
        const y = (row + 0.5) * FP;
        if (speedTiles[idx] && Math.hypot(x - goal.x, y - goal.y) <= (goal.radius || 1.5 * FP) * 0.72) {
          distances[idx] = 0;
          queue[tail++] = idx;
        }
      }
    }
    if (tail === 0 && speedTiles[target]) {
      distances[target] = 0;
      queue[tail++] = target;
    }
    while (head < tail) {
      const pos = queue[head++];
      const move = distances[pos] + 1;
      const col = pos % map.width;
      const row = Math.floor(pos / map.width);
      if (col > 0 && speedTiles[pos - 1] && distances[pos - 1] < 0) {
        distances[pos - 1] = move;
        queue[tail++] = pos - 1;
      }
      if (col + 1 < map.width && speedTiles[pos + 1] && distances[pos + 1] < 0) {
        distances[pos + 1] = move;
        queue[tail++] = pos + 1;
      }
      if (row > 0 && speedTiles[pos - map.width] && distances[pos - map.width] < 0) {
        distances[pos - map.width] = move;
        queue[tail++] = pos - map.width;
      }
      if (row + 1 < map.height && speedTiles[pos + map.width] && distances[pos + map.width] < 0) {
        distances[pos + map.width] = move;
        queue[tail++] = pos + map.width;
      }
    }
    return distances;
  }

  function reachableLine(x, y, tx, ty) {
    const steps = Math.ceil(Math.hypot(tx - x, ty - y) / (FP * 0.35));
    let prior = tileOf(x, y);
    for (let step = 1; step <= steps; step++) {
      const idx = tileOf(x + (tx - x) * step / steps, y + (ty - y) * step / steps);
      if (!speedTiles[idx]) return false;
      const rowDelta = Math.floor(idx / map.width) - Math.floor(prior / map.width);
      const colDelta = idx % map.width - prior % map.width;
      if (rowDelta && colDelta && (!speedTiles[prior + colDelta] || !speedTiles[prior + rowDelta * map.width])) return false;
      prior = idx;
    }
    return true;
  }

  function steerTo(order, unit, x, y, forceReverse = false) {
    const reverse = forceReverse ? TURN / 2 : 0;
    const direction = (heading(x - unit.x, y - unit.y) + reverse) % TURN;
    const error = angularError(direction, unit.heading);
    const ratio = error / rules.units[unit.kind].turnRate;
    order.steer = Math.round(Math.max(-1, Math.min(1, ratio)) * FP);
    const alignment = Math.abs(error);
    const throttle = alignment > 640 ? 0 : alignment > 320 ? 0.35 : 1;
    order.throttle = Math.round(FP * throttle * (forceReverse ? -1 : 1));
  }

  function navigate(order, unit, goal, dist, buddies) {
    const idx = tileOf(unit.x, unit.y);
    const row = Math.floor(idx / map.width);
    const col = idx % map.width;
    const tileDistance = dist[idx];
    if (tileDistance === 0 || pointDistance(unit, goal) <= (goal.radius || 1.5 * FP) * 0.63) return;
    if (tileDistance < 0) return;
    let bestX = unit.x;
    let bestY = unit.y;
    let best = -Infinity;
    // Look past the immediate cell when the segment stays on passable tiles.
    // This lets the steering controller carry momentum through straight runs.
    for (let dy = -3; dy <= 3; dy++) {
      const ny = row + dy;
      if (ny < 0 || ny >= map.height) continue;
      for (let dx = -3; dx <= 3; dx++) {
        const nx = col + dx;
        if (nx < 0 || nx >= map.width) continue;
        const next = ny * map.width + nx;
        if (dist[next] < 0 || dist[next] >= tileDistance) continue;
        const x = (nx + 0.5) * FP;
        const y = (ny + 0.5) * FP;
        const turn = Math.abs(angularError(heading(x - unit.x, y - unit.y), unit.heading)) / TURN;
        const lanePenalty = buddies.some(other => other.id !== unit.id && Math.hypot(other.x - x, other.y - y) < 1.35 * FP) ? 2.5 : 0;
        const merit = tileDistance - dist[next] - 2.7 * turn + (speedTiles[next] > FP ? 0.15 : 0) - lanePenalty;
        if (merit <= best || !reachableLine(unit.x, unit.y, x, y)) continue;
        best = merit;
        bestX = x;
        bestY = y;
      }
    }
    if (best > -Infinity) steerTo(order, unit, bestX, bestY);
  }

  function laneClear(unit, x, y, buddies) {
    const dx = x - unit.x;
    const dy = y - unit.y;
    const span = dx * dx + dy * dy;
    if (span < FP * FP) return true;
    for (const other of buddies) {
      if (other.id === unit.id) continue;
      const along = ((other.x - unit.x) * dx + (other.y - unit.y) * dy) / span;
      if (along <= 0 || along >= 1.04) continue;
      const gap = Math.hypot(other.x - unit.x - along * dx, other.y - unit.y - along * dy);
      if (gap < 1.05 * FP) return false;
    }
    return true;
  }

  function targetFor(unit, observation, buddies) {
    const spec = rules.units[unit.kind];
    const gun = spec.gun;
    let best = null;
    let value = -Infinity;
    for (const contact of observation.contacts) {
      if (contact.kind === "drone" && !gun.antiAir) continue;
      const distance = pointDistance(unit, contact);
      if (distance > gun.maxRange * 1.04 || distance < gun.minRange) continue;
      const angle = contact.heading * TAU / TURN;
      const travel = Math.min(18, distance / (gun.shellSpeed || FP * 2));
      const x = Math.round(contact.x + travel * contact.speed * Math.cos(angle));
      const y = Math.round(contact.y + travel * contact.speed * Math.sin(angle));
      if (!contact.seenBy.includes(unit.id) || !laneClear(unit, x, y, buddies)) continue;
      const preference = (contact.kind === "mbt" ? 4 : contact.kind === "missile" ? 5 : 0)
        - distance / (4 * FP) - 4 * contact.hpFrac / FP;
      if (preference <= value) continue;
      value = preference;
      best = {x, y, distance};
    }
    return best;
  }

  globalThis.controller = {
    draft(h) {
      const squad = ["mbt", "mbt", "apc"];
      if (squad.every(kind => h.draft.roster.includes(kind))
          && squad.reduce((cost, kind) => cost + h.draft.costs[kind], 0) <= h.draft.budget) return squad;
      return h.draft.default;
    },
    hello(h) {
      rules = h.rules;
      map = h.map;
      side = h.side;
      points = h.objectives;
      const [x, y] = map.spawns[side];
      home = {x: Math.round((x + 0.5) * FP), y: Math.round((y + 0.5) * FP), radius: rules.resupply.radius * 0.75};
      speedTiles = Int32Array.from(map.terrain, terrain => rules.terrainSpeed[terrain]);
      fields = points.map(flow);
      fields.push(flow(home));
      const ordered = points.map((point, index) => ({point, index, distance: pointDistance(point, home)}))
        .sort((a, b) => a.distance - b.distance);
      flank = ordered[0]?.index ?? 0;
      main = ordered[1]?.index ?? flank;
      if (points.length >= 3) {
        main = ordered.slice().sort((a, b) => b.point.weight - a.point.weight || a.distance - b.distance)[0].index;
        if (main === flank) flank = ordered.find(entry => entry.index !== main).index;
      }
      captureUnit = h.units.find(unit => unit.kind === "apc")?.id;
    },
    tick(o) {
      if (!o.canMove) return {units: []};
      const buddies = o.units.filter(unit => unit.alive);
      const orders = [];
      for (const unit of buddies) {
        const order = {id: unit.id, throttle: 0};
        const spec = rules.units[unit.kind];
        const target = targetFor(unit, o, buddies);
        const targetAngle = target && heading(target.x - unit.x, target.y - unit.y);
        const onAim = target && Math.abs(angularError(targetAngle, unit.turret)) < spec.gun.aimTolerance * 0.75;
        if (target) order.aimAt = [target.x, target.y];
        if (onAim && unit.reload <= 0 && unit.ammo !== 0) order.fire = [target.x, target.y];
        const shouldHold = target && unit.ammo !== 0 && (unit.reload < 6 || target.distance < 13 * FP);
        if (!shouldHold && !order.fire) {
          let index = unit.id === captureUnit ? flank : main;
          if (points.length < 3 && o.objectives[flank]?.owner !== side && o.tick < 580) index = flank;
          if (unit.id === captureUnit && o.tick > 900 && o.score[side] + 90 < o.score[1 - side]) index = main;
          if (!buddies.some(friend => friend.id === captureUnit) && unit.id === buddies[0].id && o.objectives[flank]?.owner !== side) index = flank;
          if (unit.ammo === 0) index = points.length;
          const goal = points[index] || home;
          navigate(order, unit, goal, fields[index], buddies);
        }
        orders.push(order);
      }
      return {units: orders};
    },
  };
})();
