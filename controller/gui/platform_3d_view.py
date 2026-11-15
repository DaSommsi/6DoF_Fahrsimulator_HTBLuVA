"""Real-time 3D Stewart Platform Visualizer for Home Testing & Kinematics Inspection."""

import math
import tkinter as tk
from tkinter import ttk
from typing import Callable, List, Optional, Tuple

from controller.config import (
    BASE_SERVO_COORDS_CM,
    NEUTRAL_ANGLE_RAD,
    ODD_MOTOR_FLAGS,
    PLATFORM_JOINT_COORDS_CM,
    PLATFORM_TO_BASE_DISPLACEMENT_CM,
    SERVO_ARM_LENGTH_CM,
    SERVO_BETA_DEG,
)
from controller.kinematics import PlatformPose, StewartKinematics


class StewartPlatform3DWindow:
    """
    Interactive 3D wireframe + solid-joint Tkinter Canvas viewer mirroring exact
    HTBLuVA Stewart Platform geometry, 6 servo horn angles, and live F1 G-forces.
    """

    CANVAS_W = 860
    CANVAS_H = 560

    def __init__(
        self,
        kinematics: StewartKinematics,
        onToggleMockRace: Optional[Callable[[], bool]] = None,
    ):
        self._kinematics       = kinematics
        self._onToggleMockRace = onToggleMockRace

        self._win: Optional[tk.Toplevel] = None
        self._canvas: Optional[tk.Canvas] = None
        self._loopId: Optional[str] = None

        self._camYawDeg: float   = 38.0
        self._camPitchDeg: float = 22.0
        self._camZoom: float     = 4.2
        self._dragLastX: int     = 0
        self._dragLastY: int     = 0

        self._useManualTestPose: bool = False
        self._manualVars: dict = {}
        self._statusText: str  = "Warte auf Telemetrie / Mock-Rennen..."
        self._currentPose      = PlatformPose()
        self._currentAngles    = [NEUTRAL_ANGLE_RAD] * 6
        self._getLiveStateFn: Optional[Callable[[], Tuple[PlatformPose, List[float], float, float, float, bool]]] = None

    @property
    def isOpen(self) -> bool:
        """Returns True if the 3D visualizer window is currently open."""
        try:
            return self._win is not None and bool(self._win.winfo_exists())
        except tk.TclError:
            return False

    def openWindow(
        self,
        parentRoot: tk.Tk,
        getLiveStateFn: Callable[[], Tuple[PlatformPose, List[float], float, float, float, bool]],
    ) -> None:
        """Opens or brings forward the real-time 3D platform visualizer."""
        self._getLiveStateFn = getLiveStateFn
        if self.isOpen and self._win is not None:
            self._win.deiconify()
            self._win.lift()
            return

        win = tk.Toplevel(parentRoot)
        win.title("HEXADRIVE Live 3D Stewart Plattform-Visualisierung (Home Test Suite)")
        win.geometry("900x700")
        win.configure(bg="#090d16")
        win.protocol("WM_DELETE_WINDOW", self.closeWindow)

        canvas = tk.Canvas(
            win, width=self.CANVAS_W, height=self.CANVAS_H,
            bg="#070b13", highlightthickness=1, highlightbackground="#1e293b",
        )
        canvas.pack(fill="both", expand=True, padx=10, pady=(10, 6))
        canvas.bind("<ButtonPress-1>", self._onMouseDown)
        canvas.bind("<B1-Motion>",     self._onMouseDrag)
        canvas.bind("<MouseWheel>",    self._onMouseWheel)

        self._buildControlsBar(win)
        self._win    = win
        self._canvas = canvas
        self._scheduleRedraw()

    def closeWindow(self) -> None:
        """Stops animation timer and closes the 3D viewer window cleanly."""
        if self._loopId and self._win is not None:
            try:
                self._win.after_cancel(self._loopId)
            except tk.TclError:
                pass
        self._loopId = None
        if self._win is not None:
            try:
                self._win.destroy()
            except tk.TclError:
                pass
        self._win    = None
        self._canvas = None

    def _buildControlsBar(self, parent: tk.Toplevel) -> None:
        """Builds manual test sliders and Mock-F1 toggle below the 3D viewport."""
        bar = tk.Frame(parent, bg="#0f172a", padx=10, pady=8)
        bar.pack(fill="x", padx=10, pady=(0, 10))

        topRow = tk.Frame(bar, bg="#0f172a")
        topRow.pack(fill="x", pady=(0, 6))

        self._manualCheckVar = tk.BooleanVar(value=False)
        chk = tk.Checkbutton(
            topRow, text="Manueller 3D-Testmodus (Sliders aktiv)",
            variable=self._manualCheckVar, bg="#0f172a", fg="#f8fafc",
            selectcolor="#1e293b", activebackground="#0f172a", activeforeground="#38bdf8",
            font=("Segoe UI", 9, "bold"),
        )
        chk.pack(side="left")

        if self._onToggleMockRace is not None:
            self._mockBtn = tk.Button(
                topRow, text="Mock-F1-24 Rennen Start/Stop",
                bg="#0284c7", fg="#ffffff", bd=0, padx=12, pady=4,
                font=("Segoe UI", 9, "bold"), cursor="hand2",
                command=self._handleMockToggle,
            )
            self._mockBtn.pack(side="right")

        resetBtn = tk.Button(
            topRow, text="Sliders Nullen", bg="#334155", fg="#f8fafc",
            bd=0, padx=10, pady=4, font=("Segoe UI", 9),
            command=self._resetManualSliders,
        )
        resetBtn.pack(side="right", padx=(0, 8))

        slidersRow = tk.Frame(bar, bg="#0f172a")
        slidersRow.pack(fill="x")

        specs = [
            ("Surge", -9.0, 9.0),
            ("Sway",  -9.0, 9.0),
            ("Heave", -8.0, 8.0),
            ("Roll",  -20.0, 20.0),
            ("Pitch", -20.0, 20.0),
            ("Yaw",   -20.0, 20.0),
        ]
        for label, minV, maxV in specs:
            col = tk.Frame(slidersRow, bg="#0f172a")
            col.pack(side="left", fill="x", expand=True, padx=4)
            tk.Label(col, text=label, bg="#0f172a", fg="#cbd5e1", font=("Consolas", 8)).pack()
            var = tk.DoubleVar(value=0.0)
            self._manualVars[label] = var
            scale = ttk.Scale(col, from_=minV, to=maxV, variable=var, orient="horizontal")
            scale.pack(fill="x")

    def _resetManualSliders(self) -> None:
        """Zeros all manual pose test sliders back to horizontal neutral."""
        for var in self._manualVars.values():
            var.set(0.0)

    def _handleMockToggle(self) -> None:
        """Triggers Mock-F1 toggle callback passed from Control Hub."""
        if self._onToggleMockRace is not None:
            self._onToggleMockRace()

    def _onMouseDown(self, event: tk.Event) -> None:
        """Records initial mouse coordinates for 3D camera orbiting."""
        self._dragLastX = event.x
        self._dragLastY = event.y

    def _onMouseDrag(self, event: tk.Event) -> None:
        """Rotates 3D azimuth and elevation smoothly on drag."""
        dx = event.x - self._dragLastX
        dy = event.y - self._dragLastY
        self._dragLastX = event.x
        self._dragLastY = event.y
        self._camYawDeg   = (self._camYawDeg + dx * 0.6) % 360.0
        self._camPitchDeg = max(-80.0, min(85.0, self._camPitchDeg + dy * 0.5))

    def _onMouseWheel(self, event: tk.Event) -> None:
        """Zooms the 3D camera closer or farther from the Stewart platform."""
        factor = 1.08 if event.delta > 0 else 0.92
        self._camZoom = max(2.2, min(8.5, self._camZoom * factor))

    def _scheduleRedraw(self) -> None:
        """Updates kinematics and renders the 3D wireframe scene at ~30 FPS."""
        if not self.isOpen or self._canvas is None or self._win is None:
            return

        gLong = gLat = gVert = 0.0
        mockActive = False

        if self._manualCheckVar.get():
            pose = PlatformPose(
                surgeCm=self._manualVars["Surge"].get(),
                swayCm=self._manualVars["Sway"].get(),
                heaveCm=self._manualVars["Heave"].get(),
                rollDeg=self._manualVars["Roll"].get(),
                pitchDeg=self._manualVars["Pitch"].get(),
                yawDeg=self._manualVars["Yaw"].get(),
            )
            angles = self._kinematics.calculateServoAnglesRad(pose)
            self._statusText = "MODUS: MANUELLER 3D-SLIDER-TEST"
        elif self._getLiveStateFn is not None:
            pose, angles, gLong, gLat, gVert, mockActive = self._getLiveStateFn()
            self._statusText = (
                "MODUS: MOCK-F1-24 RENNEN AKTIV (LIVE 3D)"
                if mockActive
                else "MODUS: LIVE TELEMETRIE / ESP32-SPIEGEL"
            )
        else:
            pose   = PlatformPose()
            angles = [NEUTRAL_ANGLE_RAD] * 6

        self._currentPose   = pose
        self._currentAngles = angles
        self._renderScene(pose, angles, gLong, gLat, gVert)

        self._loopId = self._win.after(33, self._scheduleRedraw)

    def _project3d(self, x: float, y: float, z: float, cx: float, cy: float) -> Tuple[float, float, float]:
        """Projects 3D world coordinates (cm) to 2D Canvas pixels with perspective."""
        yaw   = math.radians(self._camYawDeg)
        pitch = math.radians(self._camPitchDeg)

        cz = z - 36.0  # Center camera target around platform midpoint height
        rx = x * math.cos(yaw) - y * math.sin(yaw)
        ry = x * math.sin(yaw) + y * math.cos(yaw)

        ryTilt = ry * math.cos(pitch) + cz * math.sin(pitch)
        rzTilt = -ry * math.sin(pitch) + cz * math.cos(pitch)

        depth = max(80.0, 290.0 - ryTilt)
        scale = (260.0 / depth) * self._camZoom
        return cx + rx * scale, cy - rzTilt * scale, depth

    def _computeTopAndHornPoints(
        self, pose: PlatformPose, angles: List[float]
    ) -> Tuple[List[Tuple[float, float, float]], List[Tuple[float, float, float]], List[Tuple[float, float, float]]]:
        """Computes exact 3D coordinates of Base joints, Servo Horn tips, and Upper Platform joints."""
        cfg    = self._kinematics._tuning
        master = cfg.masterIntensity

        tx = max(-9.0, min(9.0, pose.swayCm * cfg.swayIntensity * cfg.swayDirection * master))
        ty = max(-9.0, min(9.0, pose.surgeCm * cfg.surgeIntensity * cfg.surgeDirection * master))
        tz = max(-8.0, min(8.0, pose.heaveCm * cfg.heaveIntensity * cfg.heaveDirection * master))

        rr = math.radians(max(-22.0, min(22.0, pose.rollDeg * cfg.rollIntensity * cfg.rollDirection * master)))
        pr = math.radians(max(-22.0, min(22.0, pose.pitchDeg * cfg.pitchIntensity * cfg.pitchDirection * master)))
        yr = math.radians(max(-22.0, min(22.0, pose.yawDeg * cfg.yawIntensity * cfg.yawDirection * master)))

        R = self._kinematics._buildRotationMatrix(rr, pr, yr)

        basePts: List[Tuple[float, float, float]] = []
        hornPts: List[Tuple[float, float, float]] = []
        platPts: List[Tuple[float, float, float]] = []

        for i in range(6):
            bx, by, bz = BASE_SERVO_COORDS_CM[i]
            basePts.append((bx, by, bz))

            beta = math.radians(SERVO_BETA_DEG[i]) + (math.pi if ODD_MOTOR_FLAGS[i] else 0.0)
            alpha = angles[i]
            hx = bx + SERVO_ARM_LENGTH_CM * math.cos(alpha) * math.cos(beta)
            hy = by + SERVO_ARM_LENGTH_CM * math.cos(alpha) * math.sin(beta)
            hz = bz + SERVO_ARM_LENGTH_CM * math.sin(alpha)
            hornPts.append((hx, hy, hz))

            jx, jy, _ = PLATFORM_JOINT_COORDS_CM[i]
            px = PLATFORM_TO_BASE_DISPLACEMENT_CM[0] + tx + R[0][0] * jx + R[0][1] * jy
            py = PLATFORM_TO_BASE_DISPLACEMENT_CM[1] + ty + R[1][0] * jx + R[1][1] * jy
            pz = PLATFORM_TO_BASE_DISPLACEMENT_CM[2] + tz + R[2][0] * jx + R[2][1] * jy
            platPts.append((px, py, pz))

        return basePts, hornPts, platPts

    def _renderScene(
        self,
        pose: PlatformPose,
        angles: List[float],
        gLong: float,
        gLat: float,
        gVert: float,
    ) -> None:
        """Draws 3D floor grid, base, servo arms, pushrods, upper platform, and HUD readouts."""
        c = self._canvas
        if c is None:
            return
        c.delete("all")

        cw = max(400, c.winfo_width())
        ch = max(300, c.winfo_height())
        cx, cy = cw * 0.5, ch * 0.54

        # Floor grid on Z = 0
        for gridPos in range(-80, 81, 20):
            p1x, p1y, _ = self._project3d(gridPos, -80, 0, cx, cy)
            p2x, p2y, _ = self._project3d(gridPos, 80, 0, cx, cy)
            c.create_line(p1x, p1y, p2x, p2y, fill="#111827")
            p3x, p3y, _ = self._project3d(-80, gridPos, 0, cx, cy)
            p4x, p4y, _ = self._project3d(80, gridPos, 0, cx, cy)
            c.create_line(p3x, p3y, p4x, p4y, fill="#111827")

        basePts, hornPts, platPts = self._computeTopAndHornPoints(pose, angles)
        pBase = [self._project3d(*p, cx, cy) for p in basePts]
        pHorn = [self._project3d(*p, cx, cy) for p in hornPts]
        pPlat = [self._project3d(*p, cx, cy) for p in platPts]

        # Base frame polygon
        basePoly = [coord for pt in pBase for coord in (pt[0], pt[1])]
        c.create_polygon(basePoly, fill="#0f172a", outline="#475569", width=2)

        # Servo arms (cyan) & Pushrods (silver-amber)
        for i in range(6):
            bx, by, _ = pBase[i]
            hx, hy, _ = pHorn[i]
            px, py, _ = pPlat[i]
            c.create_line(bx, by, hx, hy, fill="#38bdf8", width=4)
            c.create_line(hx, hy, px, py, fill="#f59e0b", width=3)
            c.create_oval(bx - 4, by - 4, bx + 4, by + 4, fill="#64748b", outline="")
            c.create_oval(hx - 4, hy - 4, hx + 4, hy + 4, fill="#38bdf8", outline="#ffffff")
            c.create_oval(px - 4, py - 4, px + 4, py + 4, fill="#ef4444", outline="#ffffff")
            c.create_text(bx + 10, by + 10, text=f"M{i+1}", fill="#94a3b8", font=("Consolas", 8))

        # Upper cockpit polygon & front orientation arrow (Y+)
        platPoly = [coord for pt in pPlat for coord in (pt[0], pt[1])]
        c.create_polygon(platPoly, fill="", outline="#ef4444", width=3)

        centerTop = (
            sum(p[0] for p in platPts) / 6.0,
            sum(p[1] for p in platPts) / 6.0,
            sum(p[2] for p in platPts) / 6.0,
        )
        noseTip = (centerTop[0], centerTop[1] + 28.0, centerTop[2])
        c2d = self._project3d(*centerTop, cx, cy)
        n2d = self._project3d(*noseTip, cx, cy)
        c.create_line(c2d[0], c2d[1], n2d[0], n2d[1], fill="#10b981", width=4, arrow=tk.LAST)
        c.create_text(n2d[0] + 12, n2d[1], text="VORNE", fill="#10b981", font=("Consolas", 9, "bold"))

        # Top-left HUD telemetry summary
        c.create_text(16, 18, anchor="w", text=self._statusText, fill="#38bdf8", font=("Consolas", 10, "bold"))
        c.create_text(
            16, 40, anchor="w",
            text=f"Pitch: {pose.pitchDeg:+5.1f}°  |  Roll: {pose.rollDeg:+5.1f}°  |  Yaw: {pose.yawDeg:+5.1f}°",
            fill="#f8fafc", font=("Consolas", 10),
        )
        c.create_text(
            16, 60, anchor="w",
            text=f"Surge: {pose.surgeCm:+5.2f} cm | Sway: {pose.swayCm:+5.2f} cm | Heave: {pose.heaveCm:+5.2f} cm",
            fill="#cbd5e1", font=("Consolas", 9),
        )
        c.create_text(
            16, 80, anchor="w",
            text=f"F1 G-Force -> Long: {gLong:+.2f}G | Lat: {gLat:+.2f}G | Vert: {gVert:+.2f}G",
            fill="#10b981", font=("Consolas", 9),
        )
        angleTxt = " | ".join(f"S{i+1}:{math.degrees(a):+5.1f}°" for i, a in enumerate(angles))
        c.create_text(16, ch - 18, anchor="w", text=f"Servo-Winkel: {angleTxt}", fill="#f59e0b", font=("Consolas", 9))
        c.create_text(cw - 16, 18, anchor="e", text="Maus ziehen = 3D drehen · Mausrad = Zoom", fill="#64748b", font=("Segoe UI", 9))
