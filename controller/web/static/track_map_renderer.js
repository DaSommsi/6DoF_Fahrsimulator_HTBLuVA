/**
 * HEXADRIVE Live 2D Track-Map & Dynamic Battle-Zoom Renderer
 * 60 FPS requestAnimationFrame interpolator across Stand-TV (/tv), Desktop App (/app),
 * and Tablet Admin Control Center (/).
 */
(function (global) {
  "use strict";

  const instances = new Map();

  function cssVar(name, fallback) {
    try {
      const val = getComputedStyle(document.documentElement).getPropertyValue(name).trim();
      return val || fallback;
    } catch (_err) {
      return fallback;
    }
  }

  class HexaTrackMapCanvas {
    constructor(canvasEl, options = {}) {
      this.canvas = canvasEl;
      this.ctx = canvasEl.getContext("2d");
      this.zoomMode = options.zoomMode || "auto"; // "auto" | "on" | "off"
      this.payload = null;
      this.curActive = { x: 0.5, z: 0.5 };
      this.curGhost = { x: 0.5, z: 0.5 };
      this.rafId = null;
      this._startLoop();
    }

    setZoomMode(mode) {
      this.zoomMode = ["auto", "on", "off"].includes(mode) ? mode : "auto";
    }

    update(payload) {
      if (!payload || !Array.isArray(payload.points)) return;
      if (!this.payload && payload.activeDot) {
        this.curActive = { x: payload.activeDot.x, z: payload.activeDot.z };
      }
      if (!this.payload && payload.ghostDot) {
        this.curGhost = { x: payload.ghostDot.x, z: payload.ghostDot.z };
      }
      this.payload = payload;
    }

    _startLoop() {
      const tick = () => {
        this._render();
        this.rafId = requestAnimationFrame(tick);
      };
      this.rafId = requestAnimationFrame(tick);
    }

    _drawPathSegments(ctx, pts, toPx, s1Idx, s2Idx, isP2P, lineWidth) {
      if (!pts.length) return;
      const drawSlice = (start, end, strokeColor) => {
        ctx.beginPath();
        ctx.strokeStyle = strokeColor;
        ctx.lineWidth = lineWidth;
        ctx.lineJoin = "round";
        ctx.lineCap = "round";
        for (let i = start; i <= end; i++) {
          const p = pts[i % pts.length];
          const [px, py] = toPx(p[0], p[1]);
          if (i === start) ctx.moveTo(px, py);
          else ctx.lineTo(px, py);
        }
        ctx.stroke();
      };

      const last = isP2P ? pts.length - 1 : pts.length;
      drawSlice(0, Math.min(s1Idx, last), "#06b6d4");
      if (s2Idx > s1Idx) drawSlice(s1Idx, Math.min(s2Idx, last), "#ef4444");
      if (last > s2Idx) drawSlice(s2Idx, last, "#10b981");
    }

    _drawDot(ctx, px, py, fill, glow, label, radius) {
      ctx.save();
      ctx.shadowColor = glow;
      ctx.shadowBlur = 14;
      ctx.fillStyle = fill;
      ctx.beginPath();
      ctx.arc(px, py, radius, 0, Math.PI * 2);
      ctx.fill();
      ctx.shadowBlur = 0;
      ctx.lineWidth = 2;
      ctx.strokeStyle = "#ffffff";
      ctx.stroke();

      if (label) {
        ctx.font = "600 11px 'JetBrains Mono', monospace";
        const tw = ctx.measureText(label).width;
        ctx.fillStyle = "rgba(8, 12, 20, 0.82)";
        ctx.fillRect(px + radius + 5, py - 9, tw + 10, 18);
        ctx.fillStyle = "#f8fafc";
        ctx.fillText(label, px + radius + 10, py + 4);
      }
      ctx.restore();
    }

    _render() {
      const canvas = this.canvas;
      const ctx = this.ctx;
      if (!canvas || !ctx) return;

      const dpr = Math.min(2, window.devicePixelRatio || 1);
      const rect = canvas.getBoundingClientRect();
      if (rect.width < 40 || rect.height < 40) return;

      const targetW = Math.round(rect.width * dpr);
      const targetH = Math.round(rect.height * dpr);
      if (canvas.width !== targetW || canvas.height !== targetH) {
        canvas.width = targetW;
        canvas.height = targetH;
      }

      ctx.save();
      ctx.scale(dpr, dpr);
      const w = rect.width;
      const h = rect.height;
      ctx.clearRect(0, 0, w, h);

      const d = this.payload;
      if (!d || !Array.isArray(d.points) || d.points.length < 3) {
        ctx.fillStyle = cssVar("--text-muted", "#94a3b8");
        ctx.font = "500 13px sans-serif";
        ctx.textAlign = "center";
        ctx.fillText("Warte auf Streckendaten...", w / 2, h / 2);
        ctx.restore();
        return;
      }

      // 60 FPS smooth lerp toward latest coordinates
      if (d.activeDot) {
        this.curActive.x += (d.activeDot.x - this.curActive.x) * 0.28;
        this.curActive.z += (d.activeDot.z - this.curActive.z) * 0.28;
      }
      if (d.ghostDot) {
        this.curGhost.x += (d.ghostDot.x - this.curGhost.x) * 0.28;
        this.curGhost.z += (d.ghostDot.z - this.curGhost.z) * 0.28;
      }

      const side = Math.min(w - 24, h - 24);
      const offX = (w - side) * 0.5;
      const offY = (h - side) * 0.5;
      const toPx = (nx, nz) => [offX + nx * side, offY + nz * side];

      // Subtle track base glow
      ctx.strokeStyle = "rgba(148, 163, 184, 0.18)";
      ctx.lineWidth = 10;
      ctx.beginPath();
      d.points.forEach((p, idx) => {
        const [px, py] = toPx(p[0], p[1]);
        if (idx === 0) ctx.moveTo(px, py);
        else ctx.lineTo(px, py);
      });
      if (!d.isPointToPoint) ctx.closePath();
      ctx.stroke();

      this._drawPathSegments(ctx, d.points, toPx, d.s1Idx || 30, d.s2Idx || 60, d.isPointToPoint, 4);

      // Start/Finish marker
      const sf = d.points[0];
      const [sfx, sfy] = toPx(sf[0], sf[1]);
      ctx.fillStyle = "#ffffff";
      ctx.fillRect(sfx - 4, sfy - 4, 8, 8);

      // Ghost dot (#1 Record or 1v1 Opponent)
      const [gx, gy] = toPx(this.curGhost.x, this.curGhost.z);
      this._drawDot(ctx, gx, gy, "#38bdf8", "#0284c7", d.ghostDot?.label || "Ghost", 6);

      // Active Driver dot
      const [ax, ay] = toPx(this.curActive.x, this.curActive.z);
      this._drawDot(ctx, ax, ay, "#10b981", "#059669", d.activeDot?.label || "Fahrer", 7.5);

      // Top-left Delta Pill
      const deltaStr = d.deltaFormatted || "--.--s";
      const deltaCol = (d.deltaMs || 0) <= 0 ? "#10b981" : "#f59e0b";
      ctx.fillStyle = "rgba(8, 12, 20, 0.78)";
      ctx.fillRect(10, 10, 148, 28);
      ctx.strokeStyle = deltaCol;
      ctx.lineWidth = 1.5;
      ctx.strokeRect(10, 10, 148, 28);
      ctx.fillStyle = deltaCol;
      ctx.font = "700 13px 'JetBrains Mono', monospace";
      ctx.fillText(`Δ ${deltaStr} (${d.gapMeters >= 0 ? "+" : ""}${Number(d.gapMeters || 0).toFixed(1)}m)`, 18, 28);

      // Dynamic Battle-Zoom Corner Loupe (+-120m magnification around close duels)
      const showLoupe = this.zoomMode === "on" || (this.zoomMode === "auto" && (d.battleZoomActive || w >= 340));
      if (showLoupe && w >= 260 && h >= 180) {
        const lSize = Math.min(132, Math.round(Math.min(w, h) * 0.42));
        const lx = w - lSize - 10;
        const ly = 10;
        const cx = (this.curActive.x + this.curGhost.x) * 0.5;
        const cz = (this.curActive.z + this.curGhost.z) * 0.5;
        const zoomSpan = 0.22; // ~120m normalized viewport
        const toLoupePx = (nx, nz) => [
          lx + lSize * 0.5 + ((nx - cx) / zoomSpan) * lSize,
          ly + lSize * 0.5 + ((nz - cz) / zoomSpan) * lSize,
        ];

        ctx.save();
        ctx.beginPath();
        ctx.rect(lx, ly, lSize, lSize);
        ctx.fillStyle = "rgba(9, 13, 24, 0.90)";
        ctx.fill();
        ctx.clip();

        this._drawPathSegments(ctx, d.points, toLoupePx, d.s1Idx || 30, d.s2Idx || 60, d.isPointToPoint, 3.5);
        const [lgx, lgy] = toLoupePx(this.curGhost.x, this.curGhost.z);
        const [lax, lay] = toLoupePx(this.curActive.x, this.curActive.z);
        this._drawDot(ctx, lgx, lgy, "#38bdf8", "#0284c7", "", 5.5);
        this._drawDot(ctx, lax, lay, "#10b981", "#059669", "", 6.5);
        ctx.restore();

        ctx.strokeStyle = d.battleZoomActive ? "#f59e0b" : "rgba(148, 163, 184, 0.45)";
        ctx.lineWidth = d.battleZoomActive ? 2 : 1;
        ctx.strokeRect(lx, ly, lSize, lSize);
        ctx.fillStyle = d.battleZoomActive ? "#f59e0b" : "#94a3b8";
        ctx.font = "700 10px 'JetBrains Mono', monospace";
        ctx.fillText(d.battleZoomActive ? "BATTLE ZOOM ±120m" : "LUPE ±120m", lx + 6, ly + 14);
      }

      ctx.restore();
    }
  }

  global.HexaTrackMapRenderer = {
    attach(canvasId, options) {
      const el = document.getElementById(canvasId);
      if (!el) return null;
      if (instances.has(canvasId)) return instances.get(canvasId);
      const inst = new HexaTrackMapCanvas(el, options);
      instances.set(canvasId, inst);
      return inst;
    },
    updateAll(payload) {
      if (!payload) return;
      instances.forEach((inst) => inst.update(payload));
    },
    setZoomAll(mode) {
      instances.forEach((inst) => inst.setZoomMode(mode));
    },
  };
})(window);
