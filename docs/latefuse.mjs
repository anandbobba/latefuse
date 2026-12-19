// The latefuse filter for robots on a plane, in JavaScript, for the web demo.
// It is a port of include/latefuse/*.hpp. tests/test_js.mjs checks that both give the same answer.

export const DEG = Math.PI / 180;
const GATE2 = 9.21;
const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));

export const VARIANTS = [
  { name: "plain", late: "now", bad: "trust", restart: false },
  { name: "gate", late: "now", bad: "reject", restart: false },
  { name: "drop+gate", late: "drop", bad: "reject", restart: false },
  { name: "rewind", late: "rewind", bad: "trust", restart: false },
  { name: "rewind+gate", late: "rewind", bad: "reject", restart: false },
  { name: "rewind+soften", late: "rewind", bad: "soften", restart: false },
  { name: "rewind+gate+restart", late: "rewind", bad: "reject", restart: true },
  { name: "rewind+soften+restart", late: "rewind", bad: "soften", restart: true },
];

// Matrices are flat arrays, row by row.
function mul(a, b, n, k, m) {
  const r = new Array(n * m).fill(0);
  for (let i = 0; i < n; i++)
    for (let j = 0; j < k; j++) {
      const v = a[i * k + j];
      if (v !== 0) for (let c = 0; c < m; c++) r[i * m + c] += v * b[j * m + c];
    }
  return r;
}
function transpose(a, n, m) {
  const r = new Array(n * m);
  for (let i = 0; i < n; i++) for (let j = 0; j < m; j++) r[j * n + i] = a[i * m + j];
  return r;
}
function inverse2(s) {
  const d = s[0] * s[3] - s[1] * s[2];
  return [s[3] / d, -s[1] / d, -s[2] / d, s[0] / d];
}

function predict(model, x, P, u, dt) {
  const c = Math.cos(x[2]), s = Math.sin(x[2]);
  const F = [1, 0, (-u[0] * s - u[1] * c) * dt, 0, 0, 1, (u[0] * c - u[1] * s) * dt, 0, 0, 0, 1, -dt, 0, 0, 0, 1];
  const nx = [
    x[0] + (u[0] * c - u[1] * s) * dt,
    x[1] + (u[0] * s + u[1] * c) * dt,
    wrap(x[2] + (u[2] - x[3]) * dt),
    x[3],
  ];
  const nP = mul(mul(F, P, 4, 4, 4), transpose(F, 4, 4), 4, 4, 4);
  nP[0] += model.speedNoise ** 2 * model.inputDt * dt;
  nP[5] += model.speedNoise ** 2 * model.inputDt * dt;
  nP[10] += model.gyroNoise ** 2 * model.inputDt * dt;
  nP[15] += model.biasWalk * dt;
  return [nx, nP];
}

function correct(x, P, m, bad) {
  let y, H;
  if (m.kind === "xy") {
    y = [m.a - x[0], m.b - x[1]];
    H = [1, 0, 0, 0, 0, 1, 0, 0];
  } else {
    const side = m.kind === "polar" ? 1 : -1;
    const dx = side * (x[0] - m.px), dy = side * (x[1] - m.py);
    const r = Math.max(Math.hypot(dx, dy), 1e-6);
    const own = m.kind === "landmark" ? x[2] : 0;
    y = [m.a - r, wrap(m.b - (Math.atan2(dy, dx) - own))];
    H = [side * dx / r, side * dy / r, 0, 0, -side * dy / (r * r), side * dx / (r * r), m.kind === "landmark" ? -1 : 0, 0];
  }
  let R = [m.sa * m.sa, 0, 0, m.sb * m.sb];
  const PHt = mul(P, transpose(H, 2, 4), 4, 4, 2);
  const HPHt = mul(H, PHt, 2, 4, 2);
  let S = HPHt.map((v, i) => v + R[i]);
  let Si = inverse2(S);
  const nis = y[0] * (Si[0] * y[0] + Si[1] * y[1]) + y[1] * (Si[2] * y[0] + Si[3] * y[1]);
  const surprising = nis > GATE2;
  if (surprising && bad === "reject") return [x, P, true];
  if (surprising && bad === "soften") {
    S = S.map((v) => v * (nis / GATE2));
    R = S.map((v, i) => v - HPHt[i]);
    Si = inverse2(S);
  }
  const K = mul(PHt, Si, 4, 2, 2);
  const nx = x.map((v, i) => v + K[i * 2] * y[0] + K[i * 2 + 1] * y[1]);
  nx[2] = wrap(nx[2]);
  const A = mul(K, H, 4, 2, 4).map((v, i) => (i % 5 === 0 ? 1 : 0) - v);
  const A1 = mul(mul(A, P, 4, 4, 4), transpose(A, 4, 4), 4, 4, 4);
  const A2 = mul(mul(K, R, 4, 2, 2), transpose(K, 4, 2), 4, 2, 4);
  return [nx, A1.map((v, i) => v + A2[i]), surprising];
}

export class LateFilter {
  constructor(model, t0, x0, P0, u0, variant, historyS = 40, dropAfterS = 0.2, restartAfter = 12) {
    Object.assign(this, { model, variant, historyS, dropAfterS, restartAfter });
    this.h = [{ t: t0, x: x0, P: P0, u: u0, m: null, row: 0, restarts: 0 }];
    this.used = this.surprising = 0;
  }
  input(t, u) {
    this.#insert({ t, u, m: null });
    while (this.h.length > 2 && this.h[1].t < t - this.historyS) this.h.shift();
  }
  measurement(m, now) {
    const stamp = this.variant.late === "now" ? now : m.stamp;
    if ((this.variant.late === "drop" && now - stamp > this.dropAfterS) || stamp < this.h[0].t) return false;
    const i = this.#insert({ t: stamp, u: null, m });
    this.used++;
    if (this.h[i].surprising) this.surprising++;
    return true;
  }
  at(t) {
    const e = this.h[this.h.length - 1];
    return t > e.t ? predict(this.model, e.x, e.P, e.u, t - e.t) : [e.x, e.P];
  }
  get restarts() { return this.h[this.h.length - 1].restarts; }

  #insert(e) {
    let i = this.h.length;
    while (i > 1 && this.h[i - 1].t > e.t) i--;
    if (i === this.h.length) this.h.push(e);
    else this.h.splice(i, 0, e);
    for (let k = i; k < this.h.length; k++) {
      if (this.h[k].m) this.h[k].u = this.h[k - 1].u;
      this.#compute(k);
    }
    return i;
  }
  #compute(k) {
    const prev = this.h[k - 1], e = this.h[k];
    let { x, P } = prev;
    e.row = prev.row;
    e.restarts = prev.restarts;
    if (e.t > prev.t) [x, P] = predict(this.model, x, P, prev.u, e.t - prev.t);
    if (e.m) {
      const before = [x, P];
      [x, P, e.surprising] = correct(x, P, e.m, this.variant.bad);
      if (e.m.kind !== "landmark") {
        e.row = e.surprising ? e.row + 1 : 0;
        if (this.variant.restart && e.row >= this.restartAfter) {
          const big = before[1].slice();
          big[0] += 300 ** 2;
          big[5] += 300 ** 2;
          big[10] += (30 * DEG) ** 2;
          [x, P] = correct(before[0], big, e.m, "soften");
          e.row = 0;
          e.restarts++;
        }
      }
    }
    e.x = x;
    e.P = P;
  }
}

// Reads the CSV format of docs/LOG_FORMAT.md.
export function parseLog(text) {
  const log = { model: { speedNoise: 0.03, gyroNoise: 0.05 * DEG, inputDt: 0.1, biasWalk: 1e-14 }, inputs: [], data: [], truth: [] };
  const size = { noise: 4, init: 7, input: 4, xy: 6, polar: 8, landmark: 8, truth: 3 };
  text.split("\n").forEach((line, i) => {
    line = line.trim();
    if (!line || line[0] === "#") return;
    const [type, ...cells] = line.split(",");
    const v = cells.map(Number);
    if (!(type in size)) throw new Error(`line ${i + 1}: unknown row type "${type.slice(0, 30)}"`);
    if (v.length !== size[type] || v.some((n) => !Number.isFinite(n)) || cells.some((c) => !c.trim()))
      throw new Error(`line ${i + 1} (${type}): needs ${size[type]} numbers`);
    if (type === "noise") log.model = { speedNoise: v[0], gyroNoise: v[1], inputDt: v[2], biasWalk: v[3] };
    else if (type === "init") {
      log.t0 = v[0];
      log.x0 = [v[1], v[2], v[3], 0];
      log.P0 = [v[4] ** 2, 0, 0, 0, 0, v[4] ** 2, 0, 0, 0, 0, v[5] ** 2, 0, 0, 0, 0, v[6] ** 2];
    } else if (type === "input") log.inputs.push({ t: v[0], u: [v[1], v[2], v[3]] });
    else if (type === "truth") log.truth.push({ t: v[0], x: v[1], y: v[2] });
    else {
      if (v[4] <= 0 || v[5] <= 0) throw new Error(`line ${i + 1}: sigma must be more than 0`);
      if (v[1] < v[0]) throw new Error(`line ${i + 1}: a reading cannot arrive before it was taken`);
      log.data.push({ arrives: v[1], m: { stamp: v[0], kind: type, a: v[2], b: v[3], sa: v[4], sb: v[5], px: v[6] || 0, py: v[7] || 0 } });
    }
  });
  if (!log.x0) throw new Error("the log has no 'init' row");
  if (!log.inputs.length) throw new Error("the log has no 'input' rows");
  sortLog(log);
  return log;
}
function sortLog(log) {
  log.inputs.sort((a, b) => a.t - b.t);
  log.truth.sort((a, b) => a.t - b.t);
  log.data.sort((a, b) => a.arrives - b.arrives);
}

// Small random generator with a seed (mulberry32).
export function rng(seed) {
  let a = seed >>> 0;
  const next = () => {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
  const uniform = (lo, hi) => lo + (hi - lo) * next();
  const gauss = (s) => s * Math.sqrt(-2 * Math.log(1 - next())) * Math.cos(2 * Math.PI * next());
  return { uniform, gauss };
}

// Adds extra delay, wrong readings and lost readings to a log.
// echo: wrong readings are always too long, like sound that bounced.
export function withFaults(log, { delay, wrong, lost }, size, seed, echo = false) {
  const g = rng(seed);
  const data = [];
  for (const d of log.data) {
    const bad = g.uniform(0, 1) < wrong, gone = g.uniform(0, 1) < lost;
    const a = echo ? g.uniform(0.1 * size, size) : g.uniform(-size, size), b = g.uniform(-1, 1);
    const m = { ...d.m };
    if (bad) {
      m.a = m.kind === "xy" ? m.a + a : Math.max(0, m.a + a);
      m.b += b * (m.kind === "xy" ? size : 10 * DEG);
      m.wrong = true;
    }
    if (!gone) data.push({ arrives: d.arrives + delay, m });
  }
  const out = { ...log, data };
  out.data.sort((p, q) => p.arrives - q.arrives);
  return out;
}

// The underwater robot: 15 minutes of "mowing the lawn", sound fix every 5 s.
export function simulate(seed) {
  const g = rng(seed), dt = 0.1;
  const log = { model: { speedNoise: 0.03, gyroNoise: 0.05 * DEG, inputDt: dt, biasWalk: 1e-14 }, inputs: [], data: [], truth: [], t0: 0 };
  let x = 300, y = -150, psi = 90 * DEG;
  const biasSigma = (20 * DEG) / 3600, bias = g.gauss(biasSigma);
  log.x0 = [x + g.gauss(3), y + g.gauss(3), wrap(psi + g.gauss(2 * DEG)), 0];
  log.P0 = [9, 0, 0, 0, 0, 9, 0, 0, 0, 0, (2 * DEG) ** 2, 0, 0, 0, 0, biasSigma ** 2];
  for (let k = 0; k <= 9000; k++) {
    const t = k * dt, leg = Math.floor(t / 230);
    const rate = t - leg * 230 < 200 ? 0 : (leg % 2 ? 1 : -1) * 6 * DEG, sway = 0.1 * Math.sin(0.05 * t);
    if (k % 10 === 0) log.truth.push({ t, x, y });
    log.inputs.push({ t, u: [1.5 + g.gauss(0.03), sway + g.gauss(0.03), rate + bias + g.gauss(0.05 * DEG)] });
    if (k && k % 50 === 0) {
      const r = Math.hypot(x, y);
      log.data.push({
        arrives: t + (2 * r) / 1500,
        m: { stamp: t, kind: "polar", a: r + g.gauss(0.5), b: wrap(Math.atan2(y, x) + g.gauss(0.5 * DEG)), sa: 0.5, sb: 0.5 * DEG, px: 0, py: 0 },
      });
    }
    x += (1.5 * Math.cos(psi) - sway * Math.sin(psi)) * dt;
    y += (1.5 * Math.sin(psi) + sway * Math.cos(psi)) * dt;
    psi = wrap(psi + rate * dt);
  }
  return log;
}

// Plays a log like a live system. Returns the live estimate at every truth time.
export function play(log, variant) {
  const f = new LateFilter(log.model, log.t0, log.x0, log.P0, log.inputs[0].u, variant);
  let i = 0, d = 0;
  while (i < log.inputs.length && log.inputs[i].t < log.t0) i++;
  const advance = (t) => {
    for (;;) {
      const ti = i < log.inputs.length ? log.inputs[i].t : Infinity;
      const td = d < log.data.length ? log.data[d].arrives : Infinity;
      if (Math.min(ti, td) > t) return;
      if (ti <= td) f.input(ti, log.inputs[i++].u);
      else {
        if (td >= log.t0) f.measurement(log.data[d].m, td);
        d++;
      }
    }
  };
  const rows = [];
  let sum = 0;
  const times = log.truth.length ? log.truth : log.inputs;
  for (const p of times) {
    if (p.t < log.t0) continue;
    advance(p.t);
    const [x] = f.at(p.t);
    const error = log.truth.length ? Math.hypot(x[0] - p.x, x[1] - p.y) : NaN;
    rows.push({ t: p.t, x: x[0], y: x[1], error });
    sum += error * error;
  }
  return { rows, rmse: Math.sqrt(sum / rows.length), worst: rows.reduce((w, r) => Math.max(w, r.error), 0), surprising: f.used ? f.surprising / f.used : 0, restarts: f.restarts };
}
