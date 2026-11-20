/**
 * HEXADRIVE Shared SVG Tournament Bracket & Podium Broadcast Renderer
 * Used by Stand-TV (/tv), Desktop App (/app), and Tablet Control Center (/).
 */
(function (global) {
  "use strict";

  function esc(str) {
    return String(str || "").replace(/[&<>"']/g, (c) => ({
      "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;"
    }[c]));
  }

  function renderBracketSvg(container, tournament) {
    if (!container) return;
    if (!tournament || !tournament.active) {
      container.innerHTML = `<div style="padding:1.25rem; text-align:center; color:var(--text-muted, #94a3b8);">Noch kein aktives Turnier gestartet.</div>`;
      return;
    }

    const rounds = tournament.rounds || [];
    if (!rounds.length) {
      // Qualifying / Shootout / Team-Cup preview table
      const parts = tournament.participants || [];
      const teams = tournament.teamStandings || [];
      const teamHtml = teams.length
        ? `<div style="margin-bottom:0.85rem; display:flex; gap:0.55rem; flex-wrap:wrap;">${teams.map((tm, i) => `
            <span class="badge mono" style="border-color:var(--accent-primary, #38bdf8);">
              #${i + 1} ${esc(tm.teamName)}: ${esc(tm.avgLapFormatted)} (${tm.driverCount})
            </span>`).join("")}</div>`
        : "";
      const rowsHtml = parts.map((p, idx) => `
        <tr>
          <td class="mono">#${p.seedRank || idx + 1}</td>
          <td><strong>${esc(p.nickname)}</strong>${p.schoolClass || p.teamName ? ` <span class="badge">${esc(p.schoolClass || p.teamName)}</span>` : ""}</td>
          <td class="mono">${esc(p.qualiFormatted)}</td>
          <td class="mono">${esc(p.status)}</td>
        </tr>`).join("");
      container.innerHTML = `${teamHtml}<div style="overflow-x:auto;"><table class="data-table queue-table" style="width:100%;"><thead><tr><th>Pos</th><th>Fahrer / Team</th><th>Quali / Best</th><th>Status</th></tr></thead><tbody>${rowsHtml || '<tr><td colspan="4" style="text-align:center;">Warte auf Anmeldungen...</td></tr>'}</tbody></table></div>`;
      return;
    }

    const colWidth = 228;
    const colGap = 46;
    const cardH = 66;
    const baseGap = 18;
    const r0Count = Math.max(1, rounds[0].matches.length);
    const totalH = Math.max(180, r0Count * (cardH + baseGap) + 46);
    const totalW = Math.max(460, rounds.length * (colWidth + colGap) + 20);

    let svgParts = [];
    const coordsMap = new Map();

    rounds.forEach((rnd, rIdx) => {
      const x = 10 + rIdx * (colWidth + colGap);
      svgParts.push(`<text x="${x + 4}" y="18" fill="#94a3b8" font-size="11" font-weight="700" font-family="sans-serif">${esc(rnd.label.toUpperCase())}</text>`);
      const stepY = (totalH - 34) / Math.max(1, rnd.matches.length);

      rnd.matches.forEach((m, mIdx) => {
        const cy = 34 + mIdx * stepY + stepY * 0.5;
        const y = cy - cardH * 0.5;
        coordsMap.set(`${rnd.roundIdx}:${m.matchOrder}`, { x, y, cy, rightX: x + colWidth });

        const isActive = (m.status === "PLAYER_A_ACTIVE" || m.status === "PLAYER_B_ACTIVE");
        const borderCol = isActive ? "#10b981" : (m.winnerId ? "#38bdf8" : "rgba(148,163,184,0.35)");
        const fillCol = isActive ? "rgba(16,185,129,0.14)" : "rgba(15,23,42,0.84)";

        const pAName = m.playerA ? esc(m.playerA.nickname) : "TBD";
        const pATime = m.playerA ? esc(m.playerA.lapFormatted) : "--:--";
        const pBName = m.playerB ? esc(m.playerB.nickname) : "TBD";
        const pBTime = m.playerB ? esc(m.playerB.lapFormatted) : "--:--";
        const winA = m.winnerId && m.playerA && m.winnerId === m.playerA.id;
        const winB = m.winnerId && m.playerB && m.winnerId === m.playerB.id;

        svgParts.push(`
          <rect x="${x}" y="${y}" width="${colWidth}" height="${cardH}" rx="10" fill="${fillCol}" stroke="${borderCol}" stroke-width="${isActive ? 2.4 : 1.3}" />
          <line x1="${x}" y1="${y + cardH / 2}" x2="${x + colWidth}" y2="${y + cardH / 2}" stroke="rgba(148,163,184,0.22)" stroke-width="1" />
          <text x="${x + 10}" y="${y + 21}" fill="${winA ? '#10b981' : '#f8fafc'}" font-size="12.5" font-weight="${winA ? '700' : '600'}" font-family="sans-serif">${pAName.slice(0, 18)}</text>
          <text x="${x + colWidth - 10}" y="${y + 21}" fill="${winA ? '#10b981' : '#cbd5e1'}" font-size="11.5" font-family="monospace" text-anchor="end">${pATime}</text>
          <text x="${x + 10}" y="${y + 51}" fill="${winB ? '#10b981' : '#f8fafc'}" font-size="12.5" font-weight="${winB ? '700' : '600'}" font-family="sans-serif">${pBName.slice(0, 18)}</text>
          <text x="${x + colWidth - 10}" y="${y + 51}" fill="${winB ? '#10b981' : '#cbd5e1'}" font-size="11.5" font-family="monospace" text-anchor="end">${pBTime}</text>
        `);

        if (rIdx > 0) {
          const prevA = coordsMap.get(`${rnd.roundIdx - 1}:${m.matchOrder * 2 - 1}`);
          const prevB = coordsMap.get(`${rnd.roundIdx - 1}:${m.matchOrder * 2}`);
          [prevA, prevB].forEach((prev) => {
            if (!prev) return;
            const midX = (prev.rightX + x) * 0.5;
            svgParts.push(`<path d="M ${prev.rightX} ${prev.cy} H ${midX} V ${cy} H ${x}" fill="none" stroke="rgba(56,189,248,0.45)" stroke-width="1.6" />`);
          });
        }
      });
    });

    container.innerHTML = `<div style="overflow-x:auto;"><svg viewBox="0 0 ${totalW} ${totalH}" style="width:100%; min-width:${Math.min(680, totalW)}px; height:auto; display:block;">${svgParts.join("")}</svg></div>`;
  }

  global.HexaTournamentUI = { renderBracketSvg };
})(window);
