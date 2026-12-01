---
name: hexadrive-ui-design
description: Authoritative UI/UX design system and anti-slop aesthetic rules for the HEXADRIVE 6DoF Driving Simulator (PC Desktop App, Web Admin Control Center, Stand-TV /tv, Mobile Check-in /checkin, and Live Ticket /ticket). Activate whenever designing, mocking up, restyling, or reviewing any GUI, HTML/CSS template, or desktop interface for HEXADRIVE.
---

# HEXADRIVE UI/UX Design Skill (Anti-Slop & Motorsport Engineering Standard)

Use this skill whenever creating **mockups, HTML/CSS prototypes, desktop GUI layouts, or redesigns** for HEXADRIVE. Its primary purpose is to prevent generic, cluttered, unreadable "AI-slop" interfaces and enforce a cohesive **Swiss-Motorsport & Precision-Engineering** aesthetic across all surfaces.

---

## 1. Core Aesthetic Direction: "Precision Motorsport Engineering"

HEXADRIVE is a real 6DoF Stewart-platform racing simulator built by HTBLuVA Salzburg — not a generic SaaS dashboard and not a cheap arcade game.

* **Visual Personality:** Clean, high-contrast, technical, calm under pressure, inspired by **F1 Pit-Wall Telemetry**, **Swiss Typography**, and **Bosch/Simucube Engineering Tools**.
* **Two Approved Surface Modes:**
  * **Daylight / Exhibition Light (`#f8fafc` base, `#ffffff` cards, `#0f172a` ink):** Best for bright exhibition halls, Admin Tablets, and Mobile Check-in where glare and readability matter.
  * **Pit-Wall / Broadcast Dark (`#090d16` / `#0f172a` base, `#111827` / `#1e293b` cards, `#f8fafc` ink):** Best for the **2nd-Monitor Stand-TV (`/tv`)**, **3D Platform Viewer**, and **In-Game HUD** so it feels like a live motorsport broadcast.
* **Color Discipline (60-30-10 Rule):**
  * **60% Neutral Canvas:** Slate/Off-White (`#f8fafc` or `#090d16`).
  * **30% Surface & Structure:** Cards, subtle `1px` borders (`#cbd5e1` light / `#1e293b` dark), muted secondary panels.
  * **10% Accent & Semantic Signals:**
    * Primary Brand / Action: Precision Sky/Cyan (`#0284c7` light / `#38bdf8` dark) or Motorsport Red (`#e11d48` / `#dc2626`) used **sparingly** for primary CTAs and active telemetry.
    * **Semantic Colors are RESERVED for real system states** (never decorative):
      * **OK / Running / Called:** `#16a34a` (`#22c55e` on dark)
      * **Warning / Prep / Paused:** `#d97706` (`#f59e0b` on dark)
      * **E-Stop / Abort / Danger:** `#dc2626` (`#ef4444` on dark)
      * **VIP / Extreme:** `#7c3aed` or `#f59e0b` badge only.

---

## 2. Anti-Slop Rules (What NEVER to Do)

To ensure designs never look cheap, amateurish, or "AI-generated", strictly avoid:

1. **NO Purple/Pink/Rainbow Neon Gradients:** No glowing multi-color gradient borders, no glassmorphism blur soup over busy backgrounds, no cyberpunk clichés.
2. **NO Emoji Clutter:** Never put emojis (`🚀`, `⚡`, `🟢`, `🛠️`) inside serious engineering buttons, table headers, or telemetry labels. Use crisp SVG icons (Lucide/Tabler style, `1.5px–2px` stroke) or clean text badges.
3. **NO Card-Inside-Card-Inside-Card Nesting:** Maximum **1 level of card elevation** on a background canvas. Use whitespace and `1px` hairlines (`--border-color`) instead of heavy drop shadows (`box-shadow` soup).
4. **NO Unaligned Forms or RandomWidths:** Every label, slider, spinbox, and input must sit on a strict **CSS Grid / 8px spacing system** (`4px, 8px, 12px, 16px, 24px, 32px`).
5. **NO Dancing Numbers:** Every lap time, countdown (`mm:ss`), G-force, angle (`rad`/`°`), and ticket number (`#001`) MUST use a monospace font with `font-variant-numeric: tabular-nums;`.
6. **NO Walls of Text:** Replace multi-sentence instruction paragraphs in UI cards with concise micro-copy, step pills, or collapsible info tooltips (`?`).
7. **NO Fake / Decorative Charts:** Only display real telemetry, real states, and real controls that map to actual HEXADRIVE capabilities.

---

## 3. Surface-Specific Design Rules

Each HEXADRIVE surface has a different user, viewing distance, and stress level. Design each one for its exact environment:

### A. Stand-TV Display (`/tv`) — *3-Meter Viewing Distance*
* **User:** Messe visitors walking by and waiting in line.
* **Rule 1 (Readability):** Minimum body/table font size `18px–22px`; active driver name `36px–48px`; countdown timer `28px–36px`. Zero `12px` clutter.
* **Rule 2 (3 Focal Zones Max):**
  1. **Active Cockpit Hero + Called Drivers** (Who is driving right now + who needs to walk up immediately).
  2. **Top-10 Leaderboard** (Highlight P1–P3 podium subtly with Gold/Silver/Bronze accents, keep lap times right-aligned in `tabular-nums`).
  3. **QR Self-Check-in Call-to-Action** (High-contrast white QR frame, even in Dark Mode, so smartphone cameras scan reliably from 1.5–2 m away, plus live wait estimate).
* **Rule 3 (Queue Limit):** Show only the next `6–8` waiting drivers so the screen never scrolls or overflows `1080p`.

### B. Admin Control Center (`/`) — *Tablet & Operator Stress-Test*
* **User:** Stand operator managing a busy crowd on a tablet or laptop.
* **Rule 1 (Thumb & Touch Ergonomics):** All primary session buttons (`1. Nächsten laden`, `2. Weiter/Start`, `Session beenden`, `NOT-STOPP`) must have at least `44px–52px` height and clear visual separation so `NOT-STOPP` is never hit by accident, yet is always reachable in `< 1 second`.
* **Rule 2 (Clear Hierarchy):**
  * **Top:** Sticky status bar (Mode, ESP32 state, Active Phase Stepper `1. Bereit → 2. Profil → 3. Einweisung → 4. Rennen → 5. Ergebnis`).
  * **Primary Zone:** Live Session Control + Live 6DoF Tablet Tuning Sliders (with big value readouts).
  * **Secondary Zone:** Queue Management Table (with direct `Ruf`, `Start`, `▲/▼`, `No-Show`, and Admin-only WhatsApp/Contact info) + VIP/Walk-in Quick Add.
  * **Collapsible / Tertiary Zone:** Hardware Debug (`Mock-F1`, `F1-Reset-Makro`, `ESP32 Start/Stop`, manual lap entry) stays tucked in a drawer so it doesn't overwhelm normal operation.
* **Rule 3 (Settings Tab):** Group the 20+ settings into logical cards (Operating Mode & Track, Timings & Limits, In-Game HUD Toggles, PIN & GDPR/Export) instead of one endless vertical scroll.

### C. Mobile Visitor Flow (`/checkin` & `/ticket/{token}`) — *One-Handed Smartphone*
* **User:** Excited exhibition visitor standing in a noisy hall on 4G/5G or Messe Wi-Fi.
* **Rule 1 (Single-Column Focus):** `max-width: 480px–540px`, centered, generous `16px` padding, `16px` minimum input font size (prevents iOS auto-zoom).
* **Rule 2 (One Primary CTA per Screen):**
  * On `/checkin`: Nickname + 1 Consent Checkbox + 1 big Submit button. Keep optional phone/email collapsed by default.
  * On `/ticket/{token}`: Clear 2-stat hero (`Position #X` + `Wartezeit`), clear ETA clock, subtle self-service buttons (`Nach hinten +X` / `Stornieren`).
* **Rule 3 (Unmissable Call-Up States):** When `alertStage === 1` (`MACH DICH BEREIT!`) or `alertStage === 2` (`DU BIST DRAN!`), the banner must dominate the top of the viewport with unmistakable color contrast and clear instruction.
* **Rule 4 (Post-Drive Trophy Moment):** When `status === "COMPLETED"`, celebrate the result: large lap time hero, Daily vs. All-Time rank cards, clean preview of the 9:16 Share Card, and prominent `Story teilen` / `PNG speichern` buttons.

### D. PC Desktop App (Control Hub & Motion Studio) — *Engineering Workstation*
* **User:** Developer or Lead Operator calibrating the 6DoF Stewart platform, ESP32, and F1 24 UDP.
* **Rule 1 (Safe Dual-Mode Split):** Keep the **Control Hub** (Launcher, `MESSE-MODUS` toggle, COM/ESP32/UDP quick bar, 5 status cards, QR preview) clean and uncluttered; put deep engineering controls (14 tuning sliders, 6DoF manual pose, sine generator, 6 individual motor sliders, sensor badges, serial terminal, CSV logger) inside the **4-Tab Motion Studio**.
* **Rule 2 (Live Feedback):** Every hardware state (`GETRENNT`, `VERBUNDEN`, `RUNNING`, `NOT-AUS AKTIV!`) and every `Soll vs. Ist` motor angle must be scannable at a glance without reading logs.

---

## 4. Non-Negotiable Functional & Safety Constraints for Designs

Any mockup or UI redesign **must preserve** these system invariants:

1. **Always-Reachable Safety Controls:** `STOP / EINSTIEG` (or `NOT-STOPP AUSLÖSEN` in Admin) must never be hidden behind modals or tabs during active operation.
2. **E-Stop Visibility:** Every screen (`Desktop Header`, `/tv`, `/`, `/ticket` pause notice) must support a high-priority `EMERGENCY_STOP` banner/state.
3. **GDPR Data Separation:** Public views (`/tv`, `/` Tab 1) must **never** include phone numbers or emails in their mockups or tables. Contact details belong strictly in the PIN-protected Admin Queue table.
4. **All Edge-Case States Must Be Designed:** Never design only the "happy path". Every view needs explicit visual states for:
   * **Empty:** Queue empty / no lap times recorded yet.
   * **Paused / Non-Messe:** `FREE_PLAY`, `WARTUNG`, `CHECK-IN PAUSIERT`, `WARTELISTE VOLL`.
   * **Offline / Disconnected:** ESP32 offline / UDP waiting / WebSocket reconnecting.
   * **Terminal Ticket States:** `COMPLETED`, `CANCELLED`, `NOSHOW`.

---

## 5. Pre-Delivery Design Quality Checklist

Before presenting any mockup, wireframe, or CSS/HTML implementation, verify:
- [ ] Does it look like a **precision motorsport engineering tool** (clean grid, restrained palette, crisp contrast) rather than a generic neon/gradient template?
- [ ] Are all numbers (times, G-forces, angles, ticket `#`) styled with `tabular-nums` monospace?
- [ ] Are primary CTAs and `NOT-STOPP` buttons sized for touch (`>= 44px`) and visually unambiguous?
- [ ] Are all empty, paused, offline, and E-Stop states accounted for?
- [ ] Is PII (`phone`, `email`) strictly absent from public `/tv` and public leaderboard designs?
