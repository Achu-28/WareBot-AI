"use strict";
/* WareBot AI dashboard.
   The browser only draws. Every algorithm runs in Python (package `warebot`) on
   the local server; this script sends requests to /api/... and animates the
   JSON it gets back (explored states, routes, schedules). */

// ------------------------------------------------------------------ constants
const SERIES = ["#2a78d6", "#eb6834", "#1baf7a", "#eda100", "#e87ba4", "#008300", "#6250d6", "#e34948"];
const DARK_LABEL = new Set(["#eda100", "#e87ba4", "#1baf7a"]);
const C = {
  floor: "#f5f6f7", grid: "#e2e6e9", rack: "#2c3e50", hazard: "#f2b705", stripe: "rgba(27,31,35,0.32)",
  explored: "rgba(42,120,214,0.30)", frontier: "rgba(27,175,122,0.72)", current: "#1c5cab",
  route: "#e8590c", casing: "#ffffff", start: "#0a8f0a", goal: "#c62f2f", dock: "#16202a",
  packing: "#6250d6", zone: "rgba(44,62,80,0.12)", ink: "#16202a", ink2: "#4a5866", ink3: "#7d8995",
  gridline: "#e3e6e9", axis: "#c3c9cf",
};
const SEARCH_LABEL = {
  "BFS": "Breadth-first search (BFS)", "DFS": "Depth-first search (DFS)",
  "IDS": "Iterative deepening search (IDS)", "UCS": "Uniform-cost search (UCS)",
  "Greedy Best-First": "Greedy best-first search", "A*": "A* search",
};
const SEARCH_ORDER = ["BFS", "DFS", "IDS", "UCS", "Greedy Best-First", "A*"];
const PICK_LABEL = {
  "Nearest Neighbour": "Nearest neighbour (greedy baseline)", "Hill Climbing": "Hill climbing (steepest 2-opt)",
  "Random-Restart HC": "Random-restart hill climbing", "Simulated Annealing": "Simulated annealing",
  "UCS (optimal)": "Uniform-cost search (exact)", "A* (optimal)": "A* with MST heuristic (exact)",
};
const SCHED_LABEL = {
  "Backtracking": "Backtracking (plain)", "BT + MRV + LCV": "Backtracking + MRV + LCV",
  "Forward Checking": "Forward checking + MRV", "MAC (AC-3)": "MAC: AC-3 after each assignment",
  "Min-Conflicts": "Min-conflicts (local search)",
};
const REDUCED_MOTION = window.matchMedia && window.matchMedia("(prefers-reduced-motion: reduce)").matches;

// ------------------------------------------------------------------ helpers
const $ = (sel, root = document) => root.querySelector(sel);
const $$ = (sel, root = document) => Array.from(root.querySelectorAll(sel));
const sameCell = (a, b) => !!a && !!b && a[0] === b[0] && a[1] === b[1];

function fmt(value, digits = 0) {
  if (value === null || value === undefined || value === "" || Number.isNaN(Number(value))) return "–";
  return Number(value).toLocaleString("en-US", {minimumFractionDigits: digits, maximumFractionDigits: digits});
}
function fmtMs(ms) {
  if (ms === null || ms === undefined) return "–";
  return ms < 10 ? fmt(ms, 2) : ms < 100 ? fmt(ms, 1) : fmt(ms, 0);
}
function intOr(value, fallback, low = -Infinity, high = Infinity) {
  const n = parseInt(value, 10);
  return Number.isFinite(n) ? Math.min(high, Math.max(low, n)) : fallback;
}
function esc(text) {
  return String(text).replace(/[&<>"']/g, ch => ({"&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;"}[ch]));
}
function stat(label, value, cls = "") {
  return `<div class="stat"><span class="label">${esc(label)}</span><span class="value ${cls}">${value}</span></div>`;
}
function keyItem(label, style, cls = "") {
  return `<span class="key"><i class="${cls}" style="${style}"></i>${esc(label)}</span>`;
}
function buildTable(table, columns, rows, opts = {}) {
  const head = "<thead><tr>" + columns.map(c => `<th class="${c.num ? "num" : ""}">${c.label}</th>`).join("") + "</tr></thead>";
  const body = "<tbody>" + rows.map((row, i) => {
    const cls = [(opts.rowClass && opts.rowClass(row, i)) || "", opts.onClick ? "clickable" : ""].join(" ").trim();
    return `<tr class="${cls}" data-i="${i}">` +
      columns.map(c => `<td class="${c.num ? "num" : ""}${c.wrap ? " wrap" : ""}">${c.cell(row, i)}</td>`).join("") + "</tr>";
  }).join("") + "</tbody>";
  table.innerHTML = head + body;
  if (opts.onClick) {
    $$("tbody tr", table).forEach(tr => tr.addEventListener("click", () => opts.onClick(rows[+tr.dataset.i], +tr.dataset.i)));
  }
}

async function api(path, body) {
  let response;
  try {
    response = await fetch(path, body === undefined ? {} : {
      method: "POST", headers: {"Content-Type": "application/json"}, body: JSON.stringify(body),
    });
  } catch (err) {
    throw new Error("Cannot reach the Python server. Start it again with: python main.py");
  }
  let data;
  try { data = await response.json(); } catch (err) { throw new Error(`The server answered with status ${response.status}.`); }
  if (!response.ok) throw new Error(data.error || `Request failed with status ${response.status}.`);
  return data;
}

function toast(message, kind = "error") {
  const box = $("#toast");
  box.textContent = message;
  box.className = `toast show ${kind}`;
  clearTimeout(toast.timer);
  toast.timer = setTimeout(() => { box.className = "toast"; }, 5200);
}

let busyCount = 0;
async function withBusy(button, task) {
  if (busyCount > 0) return undefined;          // ignore extra clicks while Python is working
  busyCount += 1;
  document.body.classList.add("busy");
  const buttons = $$(".btn");
  buttons.forEach(b => { b.disabled = true; });
  const label = button ? button.textContent : "";
  if (button) button.textContent = "Working…";
  try {
    return await task();
  } catch (err) {
    console.error(err);
    toast(err.message || String(err));
    return undefined;
  } finally {
    busyCount -= 1;
    document.body.classList.remove("busy");
    buttons.forEach(b => { b.disabled = false; });
    if (button) button.textContent = label;
  }
}

function roundRectPath(ctx, x, y, w, h, r) {
  ctx.beginPath();
  if (ctx.roundRect) { ctx.roundRect(x, y, w, h, r); return; }
  ctx.moveTo(x + r, y); ctx.arcTo(x + w, y, x + w, y + h, r); ctx.arcTo(x + w, y + h, x, y + h, r);
  ctx.arcTo(x, y + h, x, y, r); ctx.arcTo(x, y, x + w, y, r); ctx.closePath();
}

function niceStep(range, count) {
  const raw = range / Math.max(1, count);
  const mag = Math.pow(10, Math.floor(Math.log10(raw)));
  const norm = raw / mag;
  return (norm <= 1 ? 1 : norm <= 2 ? 2 : norm <= 2.5 ? 2.5 : norm <= 5 ? 5 : 10) * mag;
}

// ------------------------------------------------------------------ floor plan view
class FloorView {
  constructor(canvas, wrap, options = {}) {
    this.canvas = canvas;
    this.wrap = wrap;
    this.ctx = canvas.getContext("2d");
    this.base = document.createElement("canvas");
    this.layout = null; this.cell = 0; this.dpr = 1; this.dirty = true;
    this.overlay = null; this.current = -1;
    this.paths = []; this.markers = []; this.robot = null;
    this.showZones = !!options.zones;
    this.onCell = options.onCell || null;
    new ResizeObserver(() => this.fit()).observe(wrap);
    window.addEventListener("resize", () => this.fit());
    canvas.addEventListener("contextmenu", e => e.preventDefault());
    canvas.addEventListener("mousedown", e => this.pointer(e, true));
    canvas.addEventListener("mousemove", e => { if (e.buttons) this.pointer(e, false); });
  }

  pointer(event, isDown) {
    if (!this.onCell || !this.layout || !this.cell) return;
    const rect = this.canvas.getBoundingClientRect();
    const c = Math.floor((event.clientX - rect.left) / this.cell);
    const r = Math.floor((event.clientY - rect.top) / this.cell);
    if (r < 0 || c < 0 || r >= this.layout.rows || c >= this.layout.cols) return;
    const secondary = event.button === 2 || event.shiftKey || (!isDown && (event.buttons & 2) === 2);
    this.onCell([r, c], {secondary, isDown});
  }

  setLayout(layout) {
    this.layout = layout;
    this.overlay = new Uint8Array(layout.rows * layout.cols);
    this.current = -1; this.dirty = true;
    this.fit();
  }

  refreshFloor() { this.dirty = true; this.fit(); }
  clearOverlay() { if (this.overlay) this.overlay.fill(0); this.current = -1; }

  fit() {
    if (!this.layout) return;
    const w = this.wrap.clientWidth;
    if (w < 40) return;                                // tab hidden: draw when it is shown
    const top = this.wrap.getBoundingClientRect().top + window.scrollY;
    const h = Math.max(300, window.innerHeight - top - 78);   // leave room for the legend
    const {rows, cols} = this.layout;
    const cell = Math.max(4, Math.min(30, Math.floor(Math.min((w - 4) / cols, (h - 4) / rows))));
    const dpr = window.devicePixelRatio || 1;
    if (!this.dirty && cell === this.cell && dpr === this.dpr) return;
    this.cell = cell; this.dpr = dpr; this.dirty = false;
    const cw = cell * cols, ch = cell * rows;
    for (const cv of [this.canvas, this.base]) { cv.width = Math.round(cw * dpr); cv.height = Math.round(ch * dpr); }
    this.canvas.style.width = `${cw}px`;
    this.canvas.style.height = `${ch}px`;
    this.drawBase();
    this.render();
  }

  hazardPattern(ctx) {
    const n = 8, tile = document.createElement("canvas");
    tile.width = tile.height = n;
    const g = tile.getContext("2d");
    g.fillStyle = C.hazard; g.fillRect(0, 0, n, n);
    g.strokeStyle = C.stripe; g.lineWidth = 2.2; g.beginPath();
    for (const o of [-n, 0, n]) { g.moveTo(o, n); g.lineTo(o + n, 0); }
    g.stroke();
    return ctx.createPattern(tile, "repeat");
  }

  drawBase() {
    const L = this.layout, s = this.cell, ctx = this.base.getContext("2d");
    ctx.setTransform(this.dpr, 0, 0, this.dpr, 0, 0);
    ctx.fillStyle = C.floor; ctx.fillRect(0, 0, L.cols * s, L.rows * s);
    if (s >= 10) {
      ctx.strokeStyle = C.grid; ctx.lineWidth = 1; ctx.beginPath();
      for (let r = 0; r <= L.rows; r++) { ctx.moveTo(0, r * s + 0.5); ctx.lineTo(L.cols * s, r * s + 0.5); }
      for (let c = 0; c <= L.cols; c++) { ctx.moveTo(c * s + 0.5, 0); ctx.lineTo(c * s + 0.5, L.rows * s); }
      ctx.stroke();
    }
    const hazard = this.hazardPattern(ctx);
    for (let r = 0; r < L.rows; r++) {
      const row = L.grid[r];
      for (let c = 0; c < L.cols; c++) {
        const ch = row[c];
        if (ch === "#") { ctx.fillStyle = C.rack; ctx.fillRect(c * s, r * s, s, s); }
        else if (ch === "~") { ctx.fillStyle = hazard; ctx.fillRect(c * s, r * s, s, s); }
      }
    }
    if (this.showZones && L.kind === "warehouse" && s >= 12) {   // floor stencils in the bottom aisle
      ctx.fillStyle = "rgba(44,62,80,0.38)"; ctx.textAlign = "center"; ctx.textBaseline = "middle";
      ctx.font = `${Math.round(s * 0.72)}px "Anton", "Fira Sans", sans-serif`;
      for (let z = 0; z < L.zones; z++) {
        const c0 = Math.ceil(z * L.cols / L.zones), c1 = Math.ceil((z + 1) * L.cols / L.zones);
        ctx.fillText(`Zone ${z + 1}`, ((c0 + c1) / 2) * s, (L.rows - 0.5) * s + 0.5);
        if (z > 0) ctx.fillRect(c0 * s - 1, (L.rows - 1) * s + 2, 2, s - 4);
      }
    }
  }

  badge(ctx, cell, letter, color) {
    const s = this.cell, [r, c] = cell, pad = Math.max(0.5, s * 0.06);
    ctx.fillStyle = color;
    roundRectPath(ctx, c * s + pad, r * s + pad, s - 2 * pad, s - 2 * pad, Math.max(1.5, s * 0.18));
    ctx.fill();
    if (s >= 9) {
      ctx.fillStyle = "#fff"; ctx.textAlign = "center"; ctx.textBaseline = "middle";
      ctx.font = `600 ${Math.round(s * 0.62)}px "Fira Sans", sans-serif`;
      ctx.fillText(letter, c * s + s / 2, r * s + s / 2 + 0.5);
    }
  }

  render() {
    if (!this.layout || !this.cell) return;
    const ctx = this.ctx, s = this.cell, cols = this.layout.cols, ov = this.overlay;
    ctx.setTransform(1, 0, 0, 1, 0, 0);
    ctx.clearRect(0, 0, this.canvas.width, this.canvas.height);
    ctx.drawImage(this.base, 0, 0);
    ctx.setTransform(this.dpr, 0, 0, this.dpr, 0, 0);
    if (ov) {
      const inset = s >= 8 ? 1 : 0, w = s - 2 * inset;
      ctx.fillStyle = C.explored;
      for (let i = 0; i < ov.length; i++) if (ov[i] === 2) ctx.fillRect((i % cols) * s + inset, ((i / cols) | 0) * s + inset, w, w);
      ctx.fillStyle = C.frontier;
      for (let i = 0; i < ov.length; i++) if (ov[i] === 1) ctx.fillRect((i % cols) * s + inset, ((i / cols) | 0) * s + inset, w, w);
      if (this.current >= 0) {
        ctx.strokeStyle = C.current; ctx.lineWidth = Math.max(1.5, s * 0.14);
        ctx.strokeRect((this.current % cols) * s + 1, ((this.current / cols) | 0) * s + 1, s - 2, s - 2);
      }
    }
    for (const p of this.paths) this.drawPath(p);
    this.badge(ctx, this.layout.depot, "D", C.dock);
    this.badge(ctx, this.layout.packing, "P", C.packing);
    for (const m of this.markers) this.drawMarker(m);
    if (this.robot) this.drawRobot(this.robot);
  }

  drawPath(p) {
    const cells = p.cells;
    if (!cells || cells.length < 2) return;
    const ctx = this.ctx, s = this.cell, w = p.width || Math.max(2, s * 0.3), off = p.offset || 0;
    ctx.save();
    ctx.lineJoin = "round"; ctx.lineCap = "round";
    ctx.beginPath();
    cells.forEach(([r, c], i) => {
      const x = c * s + s / 2 + off, y = r * s + s / 2 + off;
      if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
    });
    if (p.casing !== false) { ctx.strokeStyle = C.casing; ctx.lineWidth = w + 3; ctx.stroke(); }
    ctx.strokeStyle = p.color || C.route; ctx.lineWidth = w; ctx.stroke();
    if (p.arrows && s >= 9) {
      ctx.strokeStyle = "#fff"; ctx.lineWidth = Math.max(1.2, s * 0.09);
      const every = Math.max(3, Math.round(70 / s));
      for (let i = Math.floor(every / 2); i + 1 < cells.length; i += every) {
        const [r0, c0] = cells[i], [r1, c1] = cells[i + 1];
        const x = (c0 + c1) / 2 * s + s / 2, y = (r0 + r1) / 2 * s + s / 2;
        const dx = c1 - c0, dy = r1 - r0, a = s * 0.17;
        ctx.beginPath();
        ctx.moveTo(x - dx * a - dy * a, y - dy * a + dx * a);
        ctx.lineTo(x + dx * a * 0.6, y + dy * a * 0.6);
        ctx.lineTo(x - dx * a + dy * a, y - dy * a - dx * a);
        ctx.stroke();
      }
    }
    ctx.restore();
  }

  drawMarker(m) {
    const ctx = this.ctx, s = this.cell, [r, c] = m.cell, x = c * s + s / 2, y = r * s + s / 2;
    const rad = Math.max(4.5, s * 0.46);
    ctx.save();
    ctx.textAlign = "center"; ctx.textBaseline = "middle";
    if (m.kind === "start" || m.kind === "goal") {
      ctx.fillStyle = m.kind === "start" ? C.start : C.goal;
      ctx.beginPath(); ctx.arc(x, y, rad, 0, 2 * Math.PI); ctx.fill();
      ctx.lineWidth = 2; ctx.strokeStyle = "#fff"; ctx.stroke();
      if (s >= 11) {
        ctx.fillStyle = "#fff"; ctx.font = `600 ${Math.round(s * 0.55)}px "Fira Sans", sans-serif`;
        ctx.fillText(m.kind === "start" ? "S" : "G", x, y + 0.5);
      }
    } else if (m.kind === "pick") {
      const big = s >= 12;
      ctx.fillStyle = "#fff";
      ctx.beginPath(); ctx.arc(x, y, big ? rad : Math.max(3.5, rad * 0.8), 0, 2 * Math.PI); ctx.fill();
      ctx.lineWidth = Math.max(1.5, s * 0.12); ctx.strokeStyle = C.route; ctx.stroke();
      if (big) {
        ctx.fillStyle = C.ink; ctx.font = `600 ${Math.round(s * (String(m.label).length > 1 ? 0.46 : 0.56))}px "Fira Sans", sans-serif`;
        ctx.fillText(String(m.label), x, y + 0.5);
      }
    }
    ctx.restore();
  }

  drawRobot(pos) {
    const ctx = this.ctx, s = this.cell, size = Math.max(7, s * 0.86);
    const x = pos[1] * s + s / 2, y = pos[0] * s + s / 2;
    ctx.save();
    ctx.fillStyle = C.hazard; ctx.strokeStyle = C.dock; ctx.lineWidth = Math.max(1.5, s * 0.1);
    roundRectPath(ctx, x - size / 2, y - size / 2, size, size, size * 0.25);
    ctx.fill(); ctx.stroke();
    ctx.fillStyle = C.dock;
    ctx.beginPath(); ctx.arc(x, y, size * 0.16, 0, 2 * Math.PI); ctx.fill();
    ctx.restore();
  }

}

// ------------------------------------------------------------------ line chart (cost vs iteration)
class LineChart {
  constructor(canvas, tip) {
    this.canvas = canvas; this.tip = tip; this.data = null; this.cursor = null; this.hoverX = null;
    canvas.addEventListener("mousemove", e => this.hover(e));
    canvas.addEventListener("mouseleave", () => { this.hoverX = null; this.tip.hidden = true; this.draw(); });
    new ResizeObserver(() => this.draw()).observe(canvas);
  }

  set(data) {
    this.data = data; this.cursor = null; this.hoverX = null; this.tip.hidden = true;
    this.canvas.parentElement.hidden = !data;           // no curve -> no empty chart box
    this.draw();
  }
  setCursor(x) { this.cursor = x; this.draw(); }

  geometry() {
    const w = this.canvas.clientWidth, h = this.canvas.clientHeight;
    const pad = {l: 46, r: 12, t: this.data && this.data.series.length > 1 ? 24 : 10, b: 30};
    const pts = this.data.series.flatMap(s => s.points);
    const xmax = Math.max(1, ...pts.map(p => p[0]));
    let ymin = Math.min(...pts.map(p => p[1])), ymax = Math.max(...pts.map(p => p[1]));
    if (ymin === ymax) { ymin -= 1; ymax += 1; }
    const step = niceStep(ymax - ymin, 3);
    ymin = Math.floor(ymin / step) * step; ymax = Math.ceil(ymax / step) * step;
    const X = x => pad.l + (x / xmax) * (w - pad.l - pad.r);
    const Y = y => pad.t + (1 - (y - ymin) / (ymax - ymin)) * (h - pad.t - pad.b);
    return {w, h, pad, xmax, ymin, ymax, step, X, Y};
  }

  draw() {
    const cv = this.canvas, w = cv.clientWidth, h = cv.clientHeight;
    if (!w || !h) return;
    const dpr = window.devicePixelRatio || 1;
    cv.width = Math.round(w * dpr); cv.height = Math.round(h * dpr);
    const ctx = cv.getContext("2d");
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, w, h);
    if (!this.data || !this.data.series.length || !this.data.series[0].points.length) return;
    const g = this.geometry();
    ctx.font = `12px "Fira Sans", sans-serif`;
    ctx.fillStyle = C.ink3; ctx.strokeStyle = C.gridline; ctx.lineWidth = 1;
    ctx.textAlign = "right"; ctx.textBaseline = "middle";
    for (let v = g.ymin; v <= g.ymax + 1e-9; v += g.step) {
      const y = Math.round(g.Y(v)) + 0.5;
      ctx.beginPath(); ctx.moveTo(g.pad.l, y); ctx.lineTo(w - g.pad.r, y); ctx.stroke();
      ctx.fillText(fmt(v, g.step < 1 ? 1 : 0), g.pad.l - 6, y);
    }
    ctx.strokeStyle = C.axis;
    ctx.beginPath(); ctx.moveTo(g.pad.l, h - g.pad.b + 0.5); ctx.lineTo(w - g.pad.r, h - g.pad.b + 0.5); ctx.stroke();
    ctx.textAlign = "center"; ctx.textBaseline = "top"; ctx.fillStyle = C.ink3;
    const xstep = niceStep(g.xmax, 4);
    for (let v = 0; v <= g.xmax + 1e-9; v += xstep) ctx.fillText(fmt(v, xstep < 1 ? 1 : 0), g.X(v), h - g.pad.b + 4);
    ctx.textAlign = "right"; ctx.fillText(this.data.xLabel || "", w - g.pad.r, h - 13);

    for (const s of this.data.series) {
      ctx.strokeStyle = s.color; ctx.fillStyle = s.color; ctx.lineWidth = 2; ctx.lineJoin = "round"; ctx.lineCap = "round";
      if (s.dots) {
        for (const [x, y] of s.points) {
          ctx.beginPath(); ctx.arc(g.X(x), g.Y(y), 4, 0, 2 * Math.PI);
          ctx.lineWidth = 2; ctx.strokeStyle = "#fff"; ctx.stroke(); ctx.fill();
        }
      } else {
        ctx.beginPath();
        s.points.forEach(([x, y], i) => { if (i === 0) ctx.moveTo(g.X(x), g.Y(y)); else ctx.lineTo(g.X(x), g.Y(y)); });
        ctx.stroke();
      }
    }
    if (this.data.series.length > 1) {                     // legend
      let x = g.pad.l; ctx.textAlign = "left"; ctx.textBaseline = "middle"; ctx.font = `12px "Fira Sans", sans-serif`;
      for (const s of this.data.series) {
        ctx.fillStyle = s.color;
        if (s.dots) { ctx.beginPath(); ctx.arc(x + 5, 9, 4, 0, 2 * Math.PI); ctx.fill(); }
        else ctx.fillRect(x, 8, 16, 3);
        ctx.fillStyle = C.ink2; ctx.fillText(s.name, x + 21, 9.5);
        x += 30 + ctx.measureText(s.name).width;
      }
    }
    const marker = this.hoverX !== null ? this.hoverX : this.cursor;
    if (marker !== null && marker !== undefined) {
      const x = Math.round(g.X(Math.min(marker, g.xmax))) + 0.5;
      ctx.strokeStyle = C.ink3; ctx.lineWidth = 1;
      ctx.beginPath(); ctx.moveTo(x, g.pad.t); ctx.lineTo(x, h - g.pad.b); ctx.stroke();
      for (const s of this.data.series) {
        const p = nearestPoint(s.points, marker);
        if (!p) continue;
        ctx.fillStyle = s.color; ctx.strokeStyle = "#fff"; ctx.lineWidth = 2;
        ctx.beginPath(); ctx.arc(g.X(p[0]), g.Y(p[1]), 4.5, 0, 2 * Math.PI); ctx.stroke(); ctx.fill();
      }
    }
  }

  hover(event) {
    if (!this.data || !this.data.series.length || !this.data.series[0].points.length) return;
    const g = this.geometry(), rect = this.canvas.getBoundingClientRect();
    const px = event.clientX - rect.left;
    const xVal = Math.max(0, Math.min(g.xmax, ((px - g.pad.l) / (g.w - g.pad.l - g.pad.r)) * g.xmax));
    const p0 = nearestPoint(this.data.series[0].points, xVal);
    if (!p0) return;
    this.hoverX = p0[0];
    const rows = this.data.series.map(s => {
      const p = nearestPoint(s.points, p0[0]);
      return p ? `<div class="row"><i style="background:${s.color}"></i>${esc(s.name)}: <b>${fmt(p[1], 0)}</b></div>` : "";
    }).join("");
    this.tip.innerHTML = `<div>${esc(this.data.xLabel || "x")} ${fmt(p0[0])}</div>${rows}`;
    this.tip.hidden = false;
    const left = Math.min(g.X(p0[0]) + 12, g.w - this.tip.offsetWidth - 4);
    this.tip.style.left = `${Math.max(0, left)}px`;
    this.tip.style.top = `${g.pad.t}px`;
    this.draw();
  }
}

function nearestPoint(points, x) {
  if (!points.length) return null;
  let lo = 0, hi = points.length - 1;
  while (lo < hi) { const mid = (lo + hi) >> 1; if (points[mid][0] < x) lo = mid + 1; else hi = mid; }
  if (lo > 0 && Math.abs(points[lo - 1][0] - x) < Math.abs(points[lo][0] - x)) lo -= 1;
  return points[lo];
}

// ------------------------------------------------------------------ app state + floor plan
const app = {info: null, layout: null, tab: "path"};

function isWalkable(cell) { return app.layout.grid[cell[0]][cell[1]] !== "#"; }
function setCell(cell, ch) {
  const row = app.layout.grid[cell[0]];
  app.layout.grid[cell[0]] = row.slice(0, cell[1]) + ch + row.slice(cell[1] + 1);
}
function defaultGoal(L) {
  if (L.kind !== "warehouse") return L.packing.slice();
  let best = null, bestScore = -Infinity;
  for (let r = 0; r < L.rows; r++) {
    for (let c = 0; c < L.cols; c++) {
      if (L.grid[r][c] === "#") continue;
      const nearRack = [[1, 0], [-1, 0], [0, 1], [0, -1]].some(([dr, dc]) => {
        const rr = r + dr, cc = c + dc;
        return rr >= 0 && cc >= 0 && rr < L.rows && cc < L.cols && L.grid[rr][cc] === "#";
      });
      const score = r + c;
      if (nearRack && score > bestScore) { best = [r, c]; bestScore = score; }
    }
  }
  return best || L.packing.slice();
}

async function loadFloor() {
  const kind = $("#layoutKind").value, size = $("#layoutSize").value;
  const seed = intOr($("#layoutSeed").value, 7, 0);
  const data = await api("/api/layout", {kind, size, seed});
  app.layout = data.layout;
  app.pickCells = data.pick_cells;
  describeFloor();
  pathTab.onLayout();
  pickTab.onLayout();
  schedTab.onLayout();
}

function describeFloor() {
  const L = app.layout;
  let free = 0;
  for (const row of L.grid) for (const ch of row) if (ch !== "#") free += 1;
  $("#floorInfo").textContent = `${L.rows} by ${L.cols} cells, ${fmt(free)} of them walkable`;
}

function floorEdited() {
  describeFloor();
  pathTab.view.refreshFloor();
  pickTab.floorEdited();
  schedTab.stale = true;
}

function showTab(name) {
  for (const t of ["path", "picking", "schedule", "about"]) {
    const on = t === name;
    const btn = $(`#tabbtn-${t}`);
    btn.setAttribute("aria-selected", String(on));
    btn.tabIndex = on ? 0 : -1;
    $(`#tab-${t}`).hidden = !on;
  }
  $("#floorbar").hidden = name === "about";
  app.tab = name;
  if (name === "picking") pickTab.onShow();
  if (name === "schedule") schedTab.onShow();
}

function setupTabs() {
  const names = ["path", "picking", "schedule", "about"];
  names.forEach((name, i) => {
    const btn = $(`#tabbtn-${name}`);
    btn.addEventListener("click", () => showTab(name));
    btn.addEventListener("keydown", e => {
      if (e.key !== "ArrowRight" && e.key !== "ArrowLeft") return;
      const next = names[(i + (e.key === "ArrowRight" ? 1 : names.length - 1)) % names.length];
      showTab(next);
      $(`#tabbtn-${next}`).focus();
    });
  });
}

// ------------------------------------------------------------------ Module 1: path planning
const pathTab = {
  view: null, start: null, goal: null, rows: new Map(), anim: null, compareMode: false,

  init() {
    this.view = new FloorView($("#pathCanvas"), $("#pathWrap"), {onCell: (cell, info) => this.onCell(cell, info)});
    const select = $("#pathAlgo");
    for (const name of app.info.search.algorithms) select.add(new Option(SEARCH_LABEL[name] || name, name));
    select.value = "A*";
    $("#btnPathAnimate").addEventListener("click", () => withBusy($("#btnPathAnimate"), () => this.run(true)));
    $("#btnPathRun").addEventListener("click", () => withBusy($("#btnPathRun"), () => this.run(false)));
    $("#btnPathCompare").addEventListener("click", () => withBusy($("#btnPathCompare"), () => this.compare()));
    $("#pathHeuristic").addEventListener("change", () => { this.rows.clear(); this.renderTable(); });
    this.renderLegend();
  },

  onLayout() {
    const L = app.layout;
    this.stop();
    this.start = L.depot.slice();
    this.goal = defaultGoal(L);
    this.view.setLayout(L);
    this.resetRun();
  },

  tool() { return $('input[name="pathTool"]:checked').value; },

  onCell(cell, {secondary, isDown}) {
    const tool = this.tool();
    if (tool === "route") {
      if (!isDown) return;
      if (!isWalkable(cell)) { toast("That cell is a rack. Choose a floor cell.", "info"); return; }
      if (secondary) this.goal = cell; else this.start = cell;
      this.resetRun();
      return;
    }
    const L = app.layout;
    if ([this.start, this.goal, L.depot, L.packing].some(x => sameCell(x, cell))) return;
    if (L.grid[cell[0]][cell[1]] === tool) return;
    setCell(cell, tool);
    floorEdited();
    this.resetRun();
  },

  resetRun() {
    this.stop();
    this.rows.clear();
    this.compareMode = false;
    const v = this.view;
    v.clearOverlay(); v.paths = []; v.robot = null;
    this.updateMarkers();
    this.renderTable(); this.renderLegend(); this.readout(null);
    v.render();
  },

  updateMarkers() {
    this.view.markers = [{cell: this.start, kind: "start"}, {cell: this.goal, kind: "goal"}];
  },

  stop() { if (this.anim) cancelAnimationFrame(this.anim); this.anim = null; },

  async run(animate) {
    this.stop();
    const algorithm = $("#pathAlgo").value, heuristic = $("#pathHeuristic").value;
    const data = await api("/api/search", {layout: app.layout, start: this.start, goal: this.goal, algorithm, heuristic, trace: true});
    if (this.compareMode) { this.rows.clear(); this.compareMode = false; this.renderLegend(); }
    this.rows.set(algorithm, data.result);
    this.renderTable();
    const v = this.view;
    v.paths = []; v.robot = null;
    if (data.trace_truncated) toast("This search is very long, so only its first 150,000 steps are animated.", "info");
    if (animate && !REDUCED_MOTION) this.play(data);
    else { this.applyAll(data); this.finish(data, false); }
  },

  play(data) {
    const v = this.view, ov = v.overlay, trace = data.trace;
    ov.fill(0); v.current = -1;
    const speed = intOr($("#pathSpeed").value, 6, 1, 10);
    const base = [1, 1, 2, 3, 5, 8, 13, 21, 34, 60][speed - 1];
    const perFrame = Math.max(1, Math.round(base * Math.max(1, trace.length / 3000)));
    let i = 0, expanded = 0, frontier = 0;
    this.depthLimit = null;
    const tick = () => {
      for (let n = 0; n < perFrame && i < trace.length; n++, i++) {
        const [idx, added] = trace[i];
        if (idx === -1) { ov.fill(0); frontier = 0; this.depthLimit = added; continue; }
        if (ov[idx] === 1) frontier -= 1;
        ov[idx] = 2; expanded += 1; v.current = idx;
        for (const a of added) if (ov[a] === 0) { ov[a] = 1; frontier += 1; }
      }
      this.liveReadout(expanded, frontier, data);
      v.render();
      if (i < trace.length) this.anim = requestAnimationFrame(tick);
      else { this.anim = null; this.finish(data, true); }
    };
    this.anim = requestAnimationFrame(tick);
  },

  applyAll(data) {
    const v = this.view, ov = v.overlay;
    ov.fill(0);
    for (const [idx, added] of data.trace) {
      if (idx === -1) { ov.fill(0); continue; }
      ov[idx] = 2;
      for (const a of added) if (ov[a] === 0) ov[a] = 1;
    }
  },

  finish(data, drive) {
    const v = this.view, path = data.path;
    v.current = -1;
    this.readout(data.result);
    if (!path.length) { v.render(); toast(data.result.status === "no path" ? "No route exists between these two cells." : "The search stopped at its expansion or time limit.", "info"); return; }
    if (!drive || REDUCED_MOTION || path.length < 2) {
      v.paths = [{cells: path, arrows: true}];
      v.robot = path[path.length - 1];
      v.render();
      return;
    }
    const duration = Math.min(2600, 45 * path.length), t0 = performance.now();
    const step = now => {
      const f = Math.min(1, (now - t0) / duration), pos = f * (path.length - 1), k = Math.floor(pos), frac = pos - k;
      const a = path[k], b = path[Math.min(k + 1, path.length - 1)];
      v.paths = [{cells: path.slice(0, k + 1).concat([[a[0] + (b[0] - a[0]) * frac, a[1] + (b[1] - a[1]) * frac]])}];
      v.robot = [a[0] + (b[0] - a[0]) * frac, a[1] + (b[1] - a[1]) * frac];
      v.render();
      if (f < 1) this.anim = requestAnimationFrame(step);
      else { this.anim = null; v.paths = [{cells: path, arrows: true}]; v.robot = path[path.length - 1]; v.render(); }
    };
    this.anim = requestAnimationFrame(step);
  },

  async compare() {
    this.stop();
    const heuristic = $("#pathHeuristic").value;
    const data = await api("/api/search/compare", {layout: app.layout, start: this.start, goal: this.goal, heuristic});
    this.rows.clear();
    this.compareMode = true;
    for (const r of data.results) this.rows.set(r.algorithm, r);
    const v = this.view;
    v.clearOverlay(); v.robot = null;
    const width = Math.max(2, v.cell * 0.15), gap = Math.max(1, v.cell * 0.11);
    v.paths = data.results
      .filter(r => r.path && r.path.length > 1)
      .sort((a, b) => b.cost - a.cost)
      .map(r => {
        const k = SEARCH_ORDER.indexOf(r.algorithm);
        return {cells: r.path, color: SERIES[k], width, offset: (k - 2.5) * gap, casing: false};
      });
    this.renderTable(); this.renderLegend(); this.readout(null);
    v.render();
    const best = Math.min(...data.results.filter(r => r.status === "solved").map(r => r.cost));
    const astar = data.results.find(r => r.algorithm === "A*"), ucs = data.results.find(r => r.algorithm === "UCS");
    let note = `Optimal cost ${fmt(best)}.`;
    if (astar && ucs && ucs.nodes_expanded) note += ` A* expanded ${fmt(astar.nodes_expanded)} states against ${fmt(ucs.nodes_expanded)} for UCS (${fmt(100 * (1 - astar.nodes_expanded / ucs.nodes_expanded))} % fewer).`;
    $("#pathNote").textContent = note;
  },

  liveReadout(expanded, frontier, data) {
    $("#pathReadout").innerHTML =
      stat("States expanded", fmt(expanded)) + stat("In the frontier now", fmt(Math.max(0, frontier))) +
      (this.depthLimit !== null ? stat("IDS depth limit", fmt(this.depthLimit)) : stat("Algorithm", esc(data.result.algorithm), "small"));
  },

  readout(result) {
    const box = $("#pathReadout");
    if (!result) { box.innerHTML = ""; return; }
    const solved = result.status === "solved";
    box.innerHTML =
      stat("Path cost", solved ? fmt(result.cost) : "–") + stat("Steps", solved ? fmt(result.steps) : "–") +
      stat("States expanded", fmt(result.nodes_expanded)) + stat("Peak frontier", fmt(result.max_frontier)) +
      stat("Time (ms)", fmtMs(result.time_ms)) +
      stat(result.algorithm === "IDS" ? "Depth limits tried" : "Status", result.algorithm === "IDS" ? fmt(result.iterations) : esc(result.status), "small");
  },

  renderTable() {
    const rows = SEARCH_ORDER.filter(n => this.rows.has(n)).map(n => this.rows.get(n));
    const table = $("#pathTable");
    if (!rows.length) {
      table.innerHTML = "";
      $("#pathNote").textContent = "Run an algorithm to see its path cost and how many states it explored.";
      return;
    }
    const exact = rows.filter(r => r.status === "solved" && (r.algorithm === "UCS" || r.algorithm === "A*")).map(r => r.cost);
    const best = exact.length ? Math.min(...exact) : null;
    const minExpanded = Math.min(...rows.filter(r => r.status === "solved").map(r => r.nodes_expanded));
    buildTable(table, [
      {label: "Algorithm", cell: r => `${this.compareMode ? `<span class="swatch" style="background:${SERIES[SEARCH_ORDER.indexOf(r.algorithm)]}"></span>` : ""}${esc(r.algorithm === "Greedy Best-First" ? "Greedy" : r.algorithm)}`},
      {label: "Cost", num: true, cell: r => r.status === "solved" ? fmt(r.cost) : `<span class="muted">${esc(r.status)}</span>`},
      {label: "Expanded", num: true, cell: r => fmt(r.nodes_expanded)},
      {label: "Frontier", num: true, cell: r => fmt(r.max_frontier)},
      {label: "ms", num: true, cell: r => fmtMs(r.time_ms)},
      {label: "Optimal", cell: r => {
        if (best === null || r.status !== "solved") return '<span class="muted">–</span>';
        return Math.abs(r.cost - best) < 1e-9 ? '<span class="ok">yes</span>' : `<span class="fail">+${fmt(100 * (r.cost / best - 1))} %</span>`;
      }},
    ], rows, {rowClass: r => (r.status === "solved" && r.nodes_expanded === minExpanded && best !== null && Math.abs(r.cost - best) < 1e-9) ? "best" : ""});
    if (!this.compareMode) {
      $("#pathNote").textContent = best === null
        ? "Run UCS or A* as well to know whether this route is optimal."
        : "Highlighted: the optimal route found with the fewest expansions.";
    }
  },

  renderLegend() {
    let html = keyItem("Floor, cost 1", `background:${C.floor}`) + keyItem("Rack", `background:${C.rack}`) +
      keyItem("Congestion zone, cost 3", "", "hazard");
    if (this.compareMode) {
      html += SEARCH_ORDER.map((n, k) => keyItem(n, `background:${SERIES[k]}`, "line")).join("");
    } else {
      html += keyItem("Expanded", `background:${C.explored}`) + keyItem("Frontier", `background:${C.frontier}`) +
        keyItem("Route", `background:${C.route}`, "line");
    }
    html += keyItem("Start", `background:${C.start}`, "dot") + keyItem("Goal", `background:${C.goal}`, "dot") +
      keyItem("Dock D", `background:${C.dock}`) + keyItem("Packing station P", `background:${C.packing}`);
    $("#pathLegend").innerHTML = html;
  },
};

// ------------------------------------------------------------------ Module 2: order picking
const pickTab = {
  view: null, chart: null, picks: [], segments: null, points: null, results: [], selected: null,
  anim: null, stale: true, lastRun: null,

  init() {
    this.view = new FloorView($("#pickCanvas"), $("#pickWrap"), {zones: true});
    this.chart = new LineChart($("#pickChart"), $("#pickTip"));
    const select = $("#pickAlgo");
    for (const name of app.info.picking.algorithms) select.add(new Option(PICK_LABEL[name] || name, name));
    select.value = "Simulated Annealing";
    $("#btnNewOrder").addEventListener("click", () => withBusy($("#btnNewOrder"), () => this.newOrder()));
    $("#btnPickRun").addEventListener("click", () => withBusy($("#btnPickRun"), () => this.run(false)));
    $("#btnPickAnimate").addEventListener("click", () => withBusy($("#btnPickAnimate"), () => this.run(true)));
    $("#btnPickCompare").addEventListener("click", () => withBusy($("#btnPickCompare"), () => this.compare()));
    this.renderLegend();
  },

  onLayout() {
    this.stop();
    this.view.setLayout(app.layout);
    this.picks = [];
    this.clearResults();
    this.stale = true;
    if (app.tab === "picking") this.onShow();
  },

  floorEdited() {
    this.view.refreshFloor();
    if (this.picks.some(p => !isWalkable(p))) { this.picks = []; this.stale = true; }
    this.clearResults();
  },

  onShow() {
    if (!this.stale) return;
    this.stale = false;
    setTimeout(() => withBusy(null, () => this.newOrder()), 0);
  },

  stop() { if (this.anim) cancelAnimationFrame(this.anim); this.anim = null; },

  clearResults() {
    this.results = []; this.selected = null; this.segments = null; this.points = null; this.lastRun = null;
    this.view.paths = []; this.view.robot = null;
    if (this.chart) this.chart.set(null);
    $("#pickChartNote").textContent = "Run a local-search method to see how the route cost falls.";
    $("#pickSequence").textContent = "";
    this.updateMarkers(); this.renderTable(); this.readout(null);
    this.view.render();
  },

  params() {
    return {iterations: $("#saIter").value, cooling: $("#saCooling").value, initial_temp: $("#saTemp").value,
            restarts: $("#rrRestarts").value};
  },
  algoSeed() { return intOr($("#algoSeed").value, 1, 0); },

  async newOrder() {
    this.stop();
    const k = intOr($("#pickK").value, 10, 2, 40);
    $("#pickK").value = k;
    const data = await api("/api/order", {layout: app.layout, k, seed: intOr($("#pickSeed").value, 1, 0)});
    this.picks = data.picks;
    this.clearResults();
  },

  updateMarkers() {
    this.view.markers = this.picks.map((cell, i) => ({cell, kind: "pick", label: i + 1}));
  },

  routeFor(seq, complete = true) {
    const idx = [0, ...seq];
    if (complete) idx.push(this.points.length - 1);
    const cells = [this.points[0]];
    for (let i = 0; i + 1 < idx.length; i++) {
      const a = idx[i], b = idx[i + 1];
      if (a === b) continue;
      const seg = a < b ? this.segments[`${a}-${b}`] : this.segments[`${b}-${a}`].slice().reverse();
      for (let j = 1; j < seg.length; j++) cells.push(seg[j]);
    }
    return cells;
  },

  async run(animate) {
    this.stop();
    if (!this.picks.length) { await this.newOrder(); }
    const algorithm = $("#pickAlgo").value;
    const data = await api("/api/picking", {layout: app.layout, picks: this.picks, algorithm, seed: this.algoSeed(), params: this.params()});
    this.segments = data.segments; this.points = data.points; this.lastRun = data;
    const row = Object.assign({}, data.result, {order: data.order, route: data.route});
    this.results = this.results.filter(r => r.algorithm !== algorithm && !r.fromCompare);
    this.results.push(row);
    this.selected = algorithm;
    this.renderTable();
    this.drawChart(data);
    this.readout(data);
    if (animate && !REDUCED_MOTION && data.snapshots.length > 1) this.play(data);
    else this.showRoute(row);
  },

  showRoute(row) {
    this.view.paths = row.route && row.route.length > 1 ? [{cells: row.route, arrows: true}] : [];
    this.view.render();
    $("#pickSequence").textContent = row.order && row.order.length
      ? `Visiting sequence (${row.algorithm}): D → ${row.order.join(" → ")} → P` : "";
  },

  play(data) {
    const snaps = data.snapshots, isNN = data.result.algorithm === "Nearest Neighbour";
    const framesPer = Math.max(2, Math.round(260 / snaps.length));
    let i = 0, frame = 0;
    const tick = () => {
      if (frame % framesPer === 0) {
        const [iteration, seq] = snaps[i];
        const complete = !isNN || seq.length === this.picks.length;
        this.view.paths = [{cells: this.routeFor(seq, complete), arrows: complete}];
        this.view.render();
        this.chart.setCursor(iteration);
        $("#pickSequence").textContent = `${isNN ? "Step" : "Iteration"} ${fmt(iteration)}: D → ${seq.join(" → ")}${complete ? " → P" : ""}`;
        i += 1;
      }
      frame += 1;
      if (i < snaps.length) this.anim = requestAnimationFrame(tick);
      else { this.anim = null; this.chart.setCursor(null); this.showRoute(this.results.find(r => r.algorithm === data.result.algorithm)); }
    };
    this.anim = requestAnimationFrame(tick);
  },

  drawChart(data) {
    const name = data.result.algorithm, h = data.history;
    const note = $("#pickChartNote");
    if (name === "Simulated Annealing") {
      this.chart.set({xLabel: "Iteration", series: [
        {name: "Current route", color: SERIES[0], points: h.map(r => [r[0], r[1]])},
        {name: "Best so far", color: SERIES[1], points: h.map(r => [r[0], r[2]])},
      ]});
      const e = data.extra;
      note.textContent = `Start temperature ${fmt(e.T0, 1)}, cooling α = ${fmt(e.alpha, 5)}. ${fmt(e.uphill_accepted)} worse moves were accepted to escape local minima.`;
    } else if (name === "Hill Climbing") {
      this.chart.set({xLabel: "Improving 2-opt move", series: [{name: "Route cost", color: SERIES[0], points: h.map(r => [r[0], r[1]])}]});
      note.textContent = `Stopped after ${fmt(data.result.iterations)} improving moves at a local minimum: no single 2-opt move makes the route shorter.`;
    } else if (name === "Random-Restart HC") {
      this.chart.set({xLabel: "Restart", series: [
        {name: "Local minimum of the restart", color: SERIES[0], dots: true, points: h.map(r => [r[0], r[1]])},
        {name: "Best so far", color: SERIES[1], points: h.map(r => [r[0], r[2]])},
      ]});
      note.textContent = `${fmt(data.extra.distinct_local_optima)} different local minima were found in ${fmt(data.result.iterations)} restarts.`;
    } else if (name === "Nearest Neighbour") {
      this.chart.set(null);
      note.textContent = "Nearest neighbour builds one route greedily, so there is no improvement curve. Animate it to watch the route grow.";
    } else {
      this.chart.set(null);
      note.textContent = `${name} expanded ${fmt(data.result.states_expanded)} of the ${fmt(data.extra.state_space)} (location, visited-set) states and proved this route optimal.`;
    }
  },

  async compare() {
    this.stop();
    if (!this.picks.length) await this.newOrder();
    const data = await api("/api/picking/compare", {layout: app.layout, picks: this.picks, seed: this.algoSeed(), params: this.params()});
    this.segments = data.segments; this.points = data.points;
    this.results = data.results.map(r => Object.assign(r, {fromCompare: true}));
    const solved = this.results.filter(r => r.cost !== null);
    const best = solved.reduce((a, b) => (b.cost < a.cost ? b : a), solved[0]);
    this.selected = best ? best.algorithm : null;
    this.renderTable();
    if (best) this.showRoute(best);
    this.chart.set(null);
    $("#pickChartNote").textContent = "Click a row of the results table to draw that method's route. Run a single method to see its cost curve.";
    $("#pickReadout").innerHTML = stat("Best route cost", fmt(best && best.cost)) + stat("Items", fmt(this.picks.length)) +
      stat("Methods run", fmt(solved.length));
  },

  readout(data) {
    const box = $("#pickReadout");
    if (!data) { box.innerHTML = ""; return; }
    const r = data.result;
    box.innerHTML = stat("Route cost", fmt(r.cost)) + stat("Time (ms)", fmtMs(r.time_ms)) +
      stat(r.optimal ? "States expanded" : "Evaluations", fmt(r.optimal ? r.states_expanded : r.evaluations)) +
      stat("Items", fmt(this.picks.length)) + stat("A* runs for distances", fmt(data.matrix.planner_calls)) +
      stat("Optimality", r.optimal ? "proved" : "not guaranteed", r.optimal ? "small good" : "small");
  },

  renderTable() {
    const table = $("#pickTable");
    if (!this.results.length) { table.innerHTML = ""; return; }
    const order = app.info.picking.algorithms;
    const rows = this.results.slice().sort((a, b) => order.indexOf(a.algorithm) - order.indexOf(b.algorithm));
    const costs = rows.filter(r => r.cost !== null).map(r => r.cost);
    const best = costs.length ? Math.min(...costs) : null;
    buildTable(table, [
      {label: "Method", cell: r => esc(r.algorithm)},
      {label: "Cost", num: true, cell: r => r.cost === null ? `<span class="muted">${esc(r.status)}</span>` : fmt(r.cost)},
      {label: "Gap", num: true, cell: r => r.cost === null || best === null ? "–" : (r.cost - best < 1e-9 ? '<span class="ok">best</span>' : `+${fmt(100 * (r.cost / best - 1), 1)} %`)},
      {label: "ms", num: true, cell: r => fmtMs(r.time_ms)},
      {label: "Evaluated", num: true, cell: r => fmt(r.evaluations)},
      {label: "Optimal", cell: r => r.optimal ? '<span class="ok">proved</span>' : '<span class="muted">no proof</span>'},
    ], rows, {
      rowClass: r => (r.algorithm === this.selected ? "selected" : ""),
      onClick: r => { if (!r.route || !r.route.length) return; this.stop(); this.selected = r.algorithm; this.renderTable(); this.showRoute(r); },
    });
  },

  renderLegend() {
    $("#pickLegend").innerHTML = keyItem("Rack", `background:${C.rack}`) + keyItem("Congestion zone, cost 3", "", "hazard") +
      keyItem("Pick location, numbered by item", "background:#fff;border:2px solid " + C.route, "dot") +
      keyItem("Robot route", `background:${C.route}`, "line") + keyItem("Dock D", `background:${C.dock}`) +
      keyItem("Packing station P", `background:${C.packing}`);
  },
};

// ------------------------------------------------------------------ Module 3: robot scheduling
const schedTab = {
  instance: null, stats: null, assignment: [], results: [], anim: null, stale: true, highlight: -1, status: "",

  init() {
    const select = $("#schedAlgo");
    for (const name of app.info.scheduling.solvers) select.add(new Option(SCHED_LABEL[name] || name, name));
    select.value = "MAC (AC-3)";
    $("#btnNewShift").addEventListener("click", () => withBusy($("#btnNewShift"), () => this.newShift()));
    $("#btnSchedSolve").addEventListener("click", () => withBusy($("#btnSchedSolve"), () => this.solve(false)));
    $("#btnSchedAnimate").addEventListener("click", () => withBusy($("#btnSchedAnimate"), () => this.solve(true)));
    $("#btnSchedCompare").addEventListener("click", () => withBusy($("#btnSchedCompare"), () => this.compare()));
    $("#gantt").addEventListener("click", e => {
      const job = e.target.closest(".job");
      this.highlight = job ? +job.dataset.i : -1;
      this.renderGantt(this.assignment); this.renderOrders();
    });
  },

  onLayout() { this.stale = true; if (app.tab === "schedule") this.onShow(); },
  onShow() {
    if (!this.stale) return;
    this.stale = false;
    setTimeout(() => withBusy(null, () => this.newShift()), 0);
  },
  stop() { if (this.anim) cancelAnimationFrame(this.anim); this.anim = null; },

  async newShift() {
    this.stop();
    const body = {layout: app.layout, n_orders: intOr($("#schedOrders").value, 14, 2, 30),
                  n_robots: intOr($("#schedRobots").value, 4, 1, 6), difficulty: $("#schedDifficulty").value,
                  seed: intOr($("#schedSeed").value, 3, 0)};
    const data = await api("/api/schedule/generate", body);
    this.instance = data.instance; this.stats = data.stats;
    this.assignment = new Array(this.instance.orders.length).fill(null);
    this.results = []; this.highlight = -1;
    this.status = `${this.instance.orders.length} orders, ${this.instance.robots.length} robots and ${this.instance.n_slots} time slots of ${fmt(this.instance.slot_seconds)} time units. Not scheduled yet.`;
    this.renderAll();
    $("#schedReadout").innerHTML = "";
    $("#schedNote").textContent = "Solve the shift to check every constraint.";
  },

  renderAll() { this.renderGantt(this.assignment); this.renderOrders(); this.renderFacts(); this.renderTable(); this.renderLegend(); },

  async solve(animate) {
    this.stop();
    if (!this.instance) await this.newShift();
    const algorithm = $("#schedAlgo").value;
    const data = await api("/api/schedule/solve", {instance: this.instance, algorithm, seed: 1, trace: animate});
    this.results = this.results.filter(r => r.algorithm !== algorithm);
    this.results.push(Object.assign({}, data.result, {valid: data.valid}));
    this.renderTable();
    if (animate && !REDUCED_MOTION && data.trace.length) this.play(data);
    else this.finish(data);
  },

  play(data) {
    const trace = data.trace, n = this.instance.orders.length;
    const current = new Array(n).fill(null);
    const perFrame = Math.max(1, Math.round(trace.length / 300));
    let i = 0, assigns = 0, undos = 0;
    const tick = () => {
      let fresh = -1;
      for (let k = 0; k < perFrame && i < trace.length; k++, i++) {
        const ev = trace[i];
        if (ev[0] === "a") { current[ev[1]] = [ev[2], ev[3]]; assigns += 1; fresh = ev[1]; }
        else { current[ev[1]] = null; undos += 1; }
      }
      this.renderGantt(current, fresh);
      const placed = current.filter(Boolean).length;
      $("#ganttStatus").textContent = `${data.result.algorithm} is searching: ${placed} of ${n} orders placed.`;
      $("#schedReadout").innerHTML = stat("Assignments", fmt(assigns)) + stat(data.result.algorithm === "Min-Conflicts" ? "Reassignments" : "Backtracks", fmt(data.result.algorithm === "Min-Conflicts" ? Math.max(0, assigns - n) : undos)) + stat("Replay", `${fmt(100 * i / trace.length)} %`, "small");
      if (i < trace.length) this.anim = requestAnimationFrame(tick);
      else { this.anim = null; this.finish(data); }
    };
    this.anim = requestAnimationFrame(tick);
  },

  finish(data) {
    const r = data.result;
    this.assignment = data.assignment;
    this.renderGantt(this.assignment);
    this.renderOrders();
    let status;
    if (data.valid) status = `Solved by ${r.algorithm}. The server re-checked every constraint: no violations.`;
    else if (r.status === "unsatisfiable") status = `${r.algorithm} proved that no schedule satisfies every constraint${r.reason ? ` (${r.reason})` : ""}.`;
    else status = `${r.algorithm} stopped without a schedule: ${r.reason || r.status}.`;
    this.status = status;
    $("#ganttStatus").textContent = status;
    $("#schedReadout").innerHTML = stat("Assignments", fmt(r.assignments)) + stat("Backtracks", fmt(r.backtracks)) +
      stat("Constraint checks", fmt(r.checks)) + stat("Values pruned", fmt(r.pruned)) + stat("Time (ms)", fmtMs(r.time_ms)) +
      stat("Valid schedule", data.valid ? "yes" : "no", data.valid ? "small good" : "small bad");
    $("#schedNote").textContent = r.ac3_preprocess_removed !== undefined
      ? `AC-3 removed ${fmt(r.ac3_preprocess_removed)} values before the search started.` : "";
  },

  async compare() {
    this.stop();
    if (!this.instance) await this.newShift();
    const data = await api("/api/schedule/compare", {instance: this.instance, seed: 1});
    this.results = data.results;
    this.renderTable();
    const winner = data.results.find(r => r.algorithm === "MAC (AC-3)" && r.valid) || data.results.find(r => r.valid);
    if (winner) {
      this.assignment = winner.assignment;
      this.renderGantt(this.assignment); this.renderOrders();
      $("#ganttStatus").textContent = `Showing the schedule from ${winner.algorithm}. Every constraint is satisfied.`;
    }
    const plain = data.results.find(r => r.algorithm === "Backtracking"), mac = data.results.find(r => r.algorithm === "MAC (AC-3)");
    $("#schedNote").textContent = plain && mac
      ? `Plain backtracking needed ${fmt(plain.assignments)} assignments${plain.status === "limit reached" ? " and hit its limit" : ""}; MAC needed ${fmt(mac.assignments)}.` : "";
    $("#schedReadout").innerHTML = "";
  },

  renderGantt(assignment, fresh = -1) {
    const inst = this.instance, g = $("#gantt");
    if (!inst) { g.innerHTML = '<div class="empty">Create a shift to start.</div>'; return; }
    const T = inst.n_slots;
    g.style.gridTemplateColumns = `minmax(118px, max-content) repeat(${T}, minmax(34px, 1fr))`;
    const parts = ['<div class="corner" role="columnheader" style="grid-row:1;grid-column:1">Time slot</div>'];
    for (let t = 0; t < T; t++) parts.push(`<div class="slot" role="columnheader" style="grid-row:1;grid-column:${t + 2}">${t}</div>`);
    inst.robots.forEach((rb, r) => {
      parts.push(`<div class="robot" role="rowheader" style="grid-row:${r + 2};grid-column:1"><b>${esc(rb.name)}</b><span>${rb.capacity} kg${rb.cold ? ", cold store" : ""}</span></div>`);
      for (let t = 0; t < T; t++) {
        const charging = rb.charging.includes(t);
        parts.push(`<div class="cell${charging ? " charging" : ""}" style="grid-row:${r + 2};grid-column:${t + 2}"${charging ? ` title="${esc(rb.name)} is charging in slot ${t}"` : ""}></div>`);
      }
    });
    assignment.forEach((value, i) => {
      if (!value) return;
      const [r, t] = value, o = inst.orders[i], color = SERIES[o.zone % SERIES.length];
      const cls = ["job", DARK_LABEL.has(color) ? "dark" : "", i === this.highlight ? "hl" : "", i === fresh ? "fresh" : ""].join(" ").trim();
      const tip = `${o.name}: ${o.weight} kg, ${o.duration} slot${o.duration > 1 ? "s" : ""}, zone ${o.zone + 1}${o.cold ? ", cold store" : ""}. Window: start at ${o.release} or later, finish by ${o.deadline}.`;
      parts.push(`<div class="${cls}" data-i="${i}" style="grid-row:${r + 2};grid-column:${t + 2} / span ${o.duration};background:${color}" title="${esc(tip)}">${esc(o.name)}<small>${o.weight} kg</small></div>`);
    });
    g.innerHTML = parts.join("");
    $("#ganttStatus").textContent = this.status;
  },

  renderOrders() {
    const inst = this.instance;
    if (!inst) return;
    const names = inst.orders.map(o => o.name), rules = inst.orders.map(() => []);
    for (const [a, b] of inst.precedences) { rules[a].push(`before ${names[b]}`); rules[b].push(`after ${names[a]}`); }
    for (const [a, b] of inst.same_robot) { rules[a].push(`same robot as ${names[b]}`); rules[b].push(`same robot as ${names[a]}`); }
    const rows = inst.orders.map((o, i) => ({o, i}));
    buildTable($("#ordersTable"), [
      {label: "Order", cell: ({o}) => `<span class="swatch" style="background:${SERIES[o.zone % SERIES.length]}"></span>${esc(o.name)}`},
      {label: "Items", num: true, cell: ({o}) => o.items.length ? fmt(o.items.length) : "–"},
      {label: "Route cost", num: true, cell: ({o}) => o.tour_cost ? fmt(o.tour_cost) : "–"},
      {label: "Slots", num: true, cell: ({o}) => fmt(o.duration)},
      {label: "Weight kg", num: true, cell: ({o}) => fmt(o.weight)},
      {label: "Start ≥", num: true, cell: ({o}) => fmt(o.release)},
      {label: "Finish ≤", num: true, cell: ({o}) => fmt(o.deadline)},
      {label: "Zone", num: true, cell: ({o}) => fmt(o.zone + 1)},
      {label: "Needs", cell: ({o}) => o.cold ? "cold-store robot" : '<span class="muted">–</span>'},
      {label: "Linked rules", wrap: true, cell: ({i}) => rules[i].length ? esc(rules[i].join(", ")) : '<span class="muted">–</span>'},
      {label: "Assigned", cell: ({i}) => {
        const v = this.assignment[i];
        return v ? `${esc(inst.robots[v[0]].name)}, slot ${v[1]}` : '<span class="muted">–</span>';
      }},
    ], rows, {
      rowClass: ({i}) => (i === this.highlight ? "selected" : ""),
      onClick: ({i}) => { this.highlight = this.highlight === i ? -1 : i; this.renderGantt(this.assignment); this.renderOrders(); },
    });
  },

  renderFacts() {
    const s = this.stats;
    if (!s) return;
    const facts = [
      ["Variables (orders)", s.variables], ["Robots", this.instance.robots.length], ["Time slots", this.instance.n_slots],
      ["Values before unary constraints", s.values_before_unary], ["Values after unary constraints", s.domain_values],
      ["Binary constraints", s.binary_constraints], ["Pairs that could share a robot", s["robot clash"]],
      ["Pairs in the same zone", s["zone clash"]], ["Precedence rules", s.precedence], ["Same-customer rules", s.consolidation],
    ];
    $("#schedFacts").innerHTML = facts.map(([k, v]) => `<dt>${esc(k)}</dt><dd>${fmt(v)}</dd>`).join("");
  },

  renderTable() {
    const table = $("#schedTable");
    if (!this.results.length) { table.innerHTML = ""; return; }
    const order = app.info.scheduling.solvers;
    const rows = this.results.slice().sort((a, b) => order.indexOf(a.algorithm) - order.indexOf(b.algorithm));
    buildTable(table, [
      {label: "Solver", cell: r => esc(r.algorithm)},
      {label: "Result", cell: r => r.valid ? '<span class="ok">valid</span>' : `<span class="fail">${esc(r.status)}</span>`},
      {label: "Assigned", num: true, cell: r => fmt(r.assignments)},
      {label: "Backtracks", num: true, cell: r => fmt(r.backtracks)},
      {label: "Checks", num: true, cell: r => fmt(r.checks)},
      {label: "ms", num: true, cell: r => fmtMs(r.time_ms)},
    ], rows);
  },

  renderLegend() {
    if (!this.instance) return;
    const zones = this.instance.n_zones;
    let html = "";
    for (let z = 0; z < zones; z++) html += keyItem(`Zone ${z + 1}`, `background:${SERIES[z % SERIES.length]}`);
    html += keyItem("Robot charging", "background:repeating-linear-gradient(45deg,#dfe4e8 0 3px,#f6f7f8 3px 6px)");
    $("#ganttLegend").innerHTML = html;
  },
};

// ------------------------------------------------------------------ start-up
async function init() {
  try {
    app.info = await api("/api/info");
  } catch (err) {
    $("#floorInfo").textContent = "Cannot reach the Python server. Start it with: python main.py";
    return;
  }
  setupTabs();
  pathTab.init();
  pickTab.init();
  schedTab.init();
  $("#btnNewFloor").addEventListener("click", () => withBusy($("#btnNewFloor"), loadFloor));
  $("#layoutKind").addEventListener("change", () => withBusy(null, loadFloor));
  $("#layoutSize").addEventListener("change", () => withBusy(null, loadFloor));
  await withBusy(null, loadFloor);
  window.warebotReady = true;
}

document.addEventListener("DOMContentLoaded", init);
