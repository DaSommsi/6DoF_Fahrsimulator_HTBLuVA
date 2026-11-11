"""Interactive GUI and CLI Manual/Test Mode for the 6DoF Simulator."""

import math
import time
import tkinter as tk
from tkinter import ttk
from typing import Dict, List
from controller.config import (
    MAX_HEAVE_CM,
    MAX_PITCH_DEG,
    MAX_ROLL_DEG,
    MAX_SERVO_ANGLE_RAD,
    MAX_SURGE_CM,
    MAX_SWAY_CM,
    MAX_YAW_DEG,
    MIN_SERVO_ANGLE_RAD,
    NEUTRAL_ANGLE_RAD,
    MotionTuningConfig,
)
from controller.games.base_game import IGameTelemetrySource
from controller.kinematics import PlatformPose, StewartKinematics
from controller.serial_client import EspSerialClient


class ManualControlModule(IGameTelemetrySource):
    """
    Provides a graphical interface (and CLI fallback) to type and send exact
    6DoF poses or raw radian motor angles, trigger driving maneuvers, and tune
    directional intensities live.
    """

    def __init__(
        self,
        kinematics: StewartKinematics,
        serialClient: EspSerialClient,
        tuningConfig: MotionTuningConfig,
    ):
        super().__init__(kinematics, serialClient)
        self._tuning          = tuningConfig
        self._sineActive      = False
        self._sineStart       = 0.0
        self._updatingSliders = False
        self._poseVars: Dict[str, tk.StringVar] = {}
        self._sliderVars: Dict[str, tk.DoubleVar] = {}
        self._gainVars: Dict[str, tk.DoubleVar] = {}
        self._invertVars: Dict[str, tk.BooleanVar] = {}

    @property
    def name(self) -> str:
        """Returns the display name of the interactive mode."""
        return "Interaktiver Test- & Manuell-Modus (GUI)"

    def run(self) -> None:
        """Launches the Tkinter GUI window, falling back to CLI if no display is available."""
        try:
            root = tk.Tk()
        except Exception as exc:
            print(f"[INFO] GUI konnte nicht gestartet werden ({exc}). Starte Konsole...")
            self._runCliFallback()
            return

        self._buildGui(root)
        self._isRunning = True

        try:
            root.mainloop()
        finally:
            self.stop()

    def _buildGui(self, root: tk.Tk) -> None:
        """Constructs the interactive Tkinter control window."""
        root.title("6DoF Fahrsimulator - Interaktiver Test & Richtungs-Tuning")
        root.geometry("920x720")
        root.configure(padx=12, pady=12)

        mainFrame = ttk.Frame(root)
        mainFrame.pack(fill=tk.BOTH, expand=True)

        self._buildDirectAngleSection(mainFrame)
        self._buildPoseControlSection(mainFrame)
        self._buildPresetManeuverSection(mainFrame)
        self._buildTuningSection(mainFrame)
        self._buildStatusSection(mainFrame)

        self._scheduleSineUpdate(root)

    def _buildDirectAngleSection(self, parent: ttk.Frame) -> None:
        """Builds the direct radian input box for typing and sending raw servo angles."""
        frame = ttk.LabelFrame(
            parent,
            text="1. Direkte Motorwinkel in Radiant tippen & senden (w0, w1, w2, w3, w4, w5)",
            padding=8,
        )
        frame.pack(fill=tk.X, pady=5)

        ttk.Label(frame, text="Winkel (rad):").pack(side=tk.LEFT, padx=(0, 6))

        self._rawAngleEntryVar = tk.StringVar(value="0.10, 0.10, 0.10, 0.10, 0.10, 0.10")
        entry = ttk.Entry(frame, textvariable=self._rawAngleEntryVar, width=42, font=("Consolas", 10))
        entry.pack(side=tk.LEFT, padx=4)
        entry.bind("<Return>", lambda _: self._onSendRawAngles())

        ttk.Button(frame, text="Winkel direkt senden", command=self._onSendRawAngles).pack(
            side=tk.LEFT, padx=6
        )
        ttk.Button(
            frame,
            text="Neutral (0.10 rad)",
            command=lambda: self._setAndSendUniformAngle(NEUTRAL_ANGLE_RAD),
        ).pack(side=tk.LEFT, padx=4)
        ttk.Button(
            frame,
            text="Tiefer Einstieg (-0.70 rad)",
            command=lambda: self._setAndSendUniformAngle(-0.70),
        ).pack(side=tk.LEFT, padx=4)

    def _buildPoseControlSection(self, parent: ttk.Frame) -> None:
        """Builds 6DoF sliders and numeric text inputs for Surge, Sway, Heave, Roll, Pitch, Yaw."""
        frame = ttk.LabelFrame(
            parent,
            text="2. 6DoF Plattform-Pose (Tippen oder Regler bewegen)",
            padding=8,
        )
        frame.pack(fill=tk.X, pady=5)

        axesSpec = [
            ("surgeCm",  "Surge (Vor/Zurueck) [cm]", -MAX_SURGE_CM,  MAX_SURGE_CM),
            ("swayCm",   "Sway (Rechts/Links) [cm]", -MAX_SWAY_CM,   MAX_SWAY_CM),
            ("heaveCm",  "Heave (Auf/Ab) [cm]",      -MAX_HEAVE_CM,  MAX_HEAVE_CM),
            ("rollDeg",  "Roll (Seitenneigung) [°]", -MAX_ROLL_DEG,  MAX_ROLL_DEG),
            ("pitchDeg", "Pitch (Nicken) [°]",       -MAX_PITCH_DEG, MAX_PITCH_DEG),
            ("yawDeg",   "Yaw (Gieren) [°]",         -MAX_YAW_DEG,   MAX_YAW_DEG),
        ]

        for rowIdx, (key, labelText, minVal, maxVal) in enumerate(axesSpec):
            ttk.Label(frame, text=labelText, width=26).grid(row=rowIdx, column=0, sticky=tk.W, pady=2)

            sliderVar = tk.DoubleVar(value=0.0)
            textVar   = tk.StringVar(value="0.00")
            self._sliderVars[key] = sliderVar
            self._poseVars[key]   = textVar

            scale = ttk.Scale(
                frame,
                from_=minVal,
                to=maxVal,
                variable=sliderVar,
                orient=tk.HORIZONTAL,
                length=320,
                command=lambda val, k=key: self._onPoseSliderChanged(k, float(val)),
            )
            scale.grid(row=rowIdx, column=1, padx=8, pady=2)

            entry = ttk.Entry(frame, textvariable=textVar, width=10, font=("Consolas", 10))
            entry.grid(row=rowIdx, column=2, padx=4, pady=2)
            entry.bind("<Return>", lambda _, k=key: self._onPoseEntryCommitted(k))

        btnRow = ttk.Frame(frame)
        btnRow.grid(row=len(axesSpec), column=0, columnspan=3, pady=(6, 2), sticky=tk.W)

        ttk.Button(btnRow, text="Eingegebene Pose berechnen & senden", command=self._onSendTypedPose).pack(
            side=tk.LEFT, padx=4
        )
        ttk.Button(btnRow, text="Alle 6 Achsen auf 0 setzen", command=self._onResetPose).pack(
            side=tk.LEFT, padx=8
        )

    def _buildPresetManeuverSection(self, parent: ttk.Frame) -> None:
        """Builds one-click driving maneuver test buttons."""
        frame = ttk.LabelFrame(
            parent,
            text="3. Fahr-Manoever Schnelltest (Simuliert G-Kraefte wie im Spiel)",
            padding=8,
        )
        frame.pack(fill=tk.X, pady=5)

        presets = [
            ("Vollbremsung (-1.4 G)",     lambda: self._triggerSimulatedG(-1.4,  0.0,  0.0)),
            ("Starkes Gasgeben (+1.1 G)", lambda: self._triggerSimulatedG( 1.1,  0.0,  0.0)),
            ("Links-Kurve (+1.3 G)",      lambda: self._triggerSimulatedG( 0.0,  1.3,  0.0)),
            ("Rechts-Kurve (-1.3 G)",     lambda: self._triggerSimulatedG( 0.0, -1.3,  0.0)),
            ("Curb / Bodenwelle",         lambda: self._triggerSimulatedG( 0.0,  0.0,  0.9)),
            ("Sinus-Dauertest An/Aus",    self._toggleSineWave),
        ]

        for label, callback in presets:
            ttk.Button(frame, text=label, command=callback).pack(side=tk.LEFT, padx=4, pady=2)

    def _buildTuningSection(self, parent: ttk.Frame) -> None:
        """Builds intensity sliders and direction inversion checkboxes."""
        frame = ttk.LabelFrame(
            parent,
            text="4. Richtungs-Staerkeregler & Invertierung (Live-Konfiguration)",
            padding=8,
        )
        frame.pack(fill=tk.X, pady=5)

        tuningAxes = [
            ("masterIntensity", None,             "Gesamt-Staerke (Master)", 0.0, 2.0),
            ("surgeIntensity",  "surgeDirection", "Surge-Staerke (Vor/Zurueck)", 0.0, 2.5),
            ("swayIntensity",   "swayDirection",  "Sway-Staerke (Rechts/Links)", 0.0, 2.5),
            ("heaveIntensity",  "heaveDirection", "Heave-Staerke (Auf/Ab)", 0.0, 2.5),
            ("rollIntensity",   "rollDirection",  "Roll-Staerke (Kurvenneigung)", 0.0, 2.5),
            ("pitchIntensity",  "pitchDirection", "Pitch-Staerke (Brems-/Gasnicken)", 0.0, 2.5),
            ("yawIntensity",    "yawDirection",   "Yaw-Staerke (Gieren)", 0.0, 2.5),
        ]

        for rowIdx, (gainAttr, dirAttr, labelText, minVal, maxVal) in enumerate(tuningAxes):
            ttk.Label(frame, text=labelText, width=30).grid(row=rowIdx, column=0, sticky=tk.W, pady=2)

            currentGain = getattr(self._tuning, gainAttr)
            gainVar     = tk.DoubleVar(value=currentGain)
            self._gainVars[gainAttr] = gainVar

            valLabel = ttk.Label(frame, text=f"{currentGain:.2f}x", width=7)
            valLabel.grid(row=rowIdx, column=2, padx=4)

            scale = ttk.Scale(
                frame,
                from_=minVal,
                to=maxVal,
                variable=gainVar,
                orient=tk.HORIZONTAL,
                length=240,
                command=lambda val, attr=gainAttr, lbl=valLabel: self._onTuningChanged(attr, float(val), lbl),
            )
            scale.grid(row=rowIdx, column=1, padx=6, pady=2)

            if dirAttr is not None:
                isInverted = getattr(self._tuning, dirAttr) < 0.0
                invVar     = tk.BooleanVar(value=isInverted)
                self._invertVars[dirAttr] = invVar

                chk = ttk.Checkbutton(
                    frame,
                    text="Richtung umkehren",
                    variable=invVar,
                    command=lambda dAttr=dirAttr: self._onDirectionToggled(dAttr),
                )
                chk.grid(row=rowIdx, column=3, padx=8, sticky=tk.W)

    def _buildStatusSection(self, parent: ttk.Frame) -> None:
        """Builds the live packet and angle readout bar at the bottom of the GUI."""
        frame = ttk.LabelFrame(parent, text="Live-Ausgabe an ESP32", padding=8)
        frame.pack(fill=tk.X, pady=5)

        self._statusPacketVar = tk.StringVar(value="Bereit - Noch kein Paket gesendet.")
        self._statusDegVar    = tk.StringVar(value="Winkel [°]: --")

        ttk.Label(frame, textvariable=self._statusPacketVar, font=("Consolas", 11, "bold")).pack(anchor=tk.W)
        ttk.Label(frame, textvariable=self._statusDegVar, font=("Consolas", 10)).pack(anchor=tk.W, pady=(2, 0))

    def _onSendRawAngles(self) -> None:
        """Parses the 6 radian angles typed by the user and sends them directly."""
        self._sineActive = False
        rawText = self._rawAngleEntryVar.get().replace(";", ",")
        parts   = [p.strip() for p in rawText.split(",") if p.strip()]

        try:
            if len(parts) == 1:
                angles = [float(parts[0])] * 6
            elif len(parts) == 6:
                angles = [float(p) for p in parts]
            else:
                self._statusPacketVar.set("[FEHLER] Bitte 1 Wert (fuer alle) oder 6 Werte mit Komma eingeben!")
                return
        except ValueError:
            self._statusPacketVar.set("[FEHLER] Ungueltige Zahlenformate in den Winkel-Eingaben!")
            return

        clamped = [max(MIN_SERVO_ANGLE_RAD, min(MAX_SERVO_ANGLE_RAD, a)) for a in angles]
        self._rawAngleEntryVar.set(", ".join(f"{a:.4f}" for a in clamped))
        self._transmitAngles(clamped)

    def _setAndSendUniformAngle(self, angleRad: float) -> None:
        """Sets all 6 motors to the same radian angle and transmits immediately."""
        self._sineActive = False
        angles = [angleRad] * 6
        self._rawAngleEntryVar.set(", ".join(f"{a:.4f}" for a in angles))
        self._transmitAngles(angles)

    def _onPoseSliderChanged(self, key: str, value: float) -> None:
        """Updates entry text and sends updated pose when a slider moves."""
        if self._updatingSliders:
            return
        self._sineActive = False
        self._poseVars[key].set(f"{value:.2f}")
        self._sendCurrentPoseFromVars()

    def _onPoseEntryCommitted(self, key: str) -> None:
        """Updates slider from typed text value and sends updated pose."""
        self._sineActive = False
        self._updatingSliders = True
        try:
            val = float(self._poseVars[key].get())
            self._sliderVars[key].set(val)
        except ValueError:
            pass
        finally:
            self._updatingSliders = False
        self._sendCurrentPoseFromVars()

    def _onSendTypedPose(self) -> None:
        """Reads all 6 typed pose entry fields, updates sliders, and sends to ESP32."""
        self._sineActive = False
        self._updatingSliders = True
        try:
            for key, textVar in self._poseVars.items():
                try:
                    self._sliderVars[key].set(float(textVar.get()))
                except ValueError:
                    pass
        finally:
            self._updatingSliders = False
        self._sendCurrentPoseFromVars()

    def _onResetPose(self) -> None:
        """Resets all 6 pose sliders to 0 and sends neutral pose."""
        self._sineActive = False
        self._updatingSliders = True
        try:
            for key in self._sliderVars:
                self._sliderVars[key].set(0.0)
                self._poseVars[key].set("0.00")
        finally:
            self._updatingSliders = False
        self._sendCurrentPoseFromVars()

    def _triggerSimulatedG(self, gLong: float, gLat: float, gVert: float) -> None:
        """Simulates a driving G-force maneuver and updates the sliders and ESP32."""
        self._sineActive = False
        pose = self._kinematics.convertTelemetryToPose(gLong, gLat, gVert, useSmoothing=False)

        self._updatingSliders = True
        try:
            for key in self._sliderVars:
                val = getattr(pose, key)
                self._sliderVars[key].set(val)
                self._poseVars[key].set(f"{val:.2f}")
        finally:
            self._updatingSliders = False

        self._sendCurrentPoseFromVars()

    def _onTuningChanged(self, attrName: str, value: float, labelWidget: ttk.Label) -> None:
        """Updates a live tuning multiplier and refreshes the current platform angles."""
        setattr(self._tuning, attrName, value)
        labelWidget.configure(text=f"{value:.2f}x")
        self._sendCurrentPoseFromVars()

    def _onDirectionToggled(self, dirAttrName: str) -> None:
        """Flips the direction sign (+1.0 / -1.0) for an axis and refreshes output."""
        isInverted = self._invertVars[dirAttrName].get()
        setattr(self._tuning, dirAttrName, -1.0 if isInverted else 1.0)
        self._sendCurrentPoseFromVars()

    def _sendCurrentPoseFromVars(self) -> None:
        """Constructs a PlatformPose from GUI variables, runs kinematics, and sends angles."""
        pose = PlatformPose(
            surgeCm=self._sliderVars["surgeCm"].get(),
            swayCm=self._sliderVars["swayCm"].get(),
            heaveCm=self._sliderVars["heaveCm"].get(),
            rollDeg=self._sliderVars["rollDeg"].get(),
            pitchDeg=self._sliderVars["pitchDeg"].get(),
            yawDeg=self._sliderVars["yawDeg"].get(),
        )
        angles = self._kinematics.calculateServoAnglesRad(pose)
        self._rawAngleEntryVar.set(", ".join(f"{a:.4f}" for a in angles))
        self._transmitAngles(angles)

    def _transmitAngles(self, anglesRad: List[float]) -> None:
        """Sends angles to ESP32 and updates the GUI status readout."""
        packet = self._serialClient.sendAnglesRad(anglesRad)
        degStr = ", ".join(f"M{i+1}:{math.degrees(a):+5.1f}°" for i, a in enumerate(anglesRad))
        self._statusPacketVar.set(f"Gesendet: {packet}")
        self._statusDegVar.set(f"Winkel [°]: {degStr}")

    def _toggleSineWave(self) -> None:
        """Toggles continuous smooth sine-wave test motion."""
        self._sineActive = not self._sineActive
        self._sineStart  = time.time()

    def _scheduleSineUpdate(self, root: tk.Tk) -> None:
        """Periodic timer callback for continuous sine-wave motion testing."""
        if self._sineActive:
            elapsed = time.time() - self._sineStart
            pose = PlatformPose(
                surgeCm=4.0 * math.sin(elapsed * 2.0),
                swayCm=4.0 * math.cos(elapsed * 1.5),
                heaveCm=3.0 * math.sin(elapsed * 2.5),
                rollDeg=8.0 * math.sin(elapsed * 1.8),
                pitchDeg=8.0 * math.cos(elapsed * 2.2),
                yawDeg=6.0 * math.sin(elapsed * 1.2),
            )
            self._updatingSliders = True
            try:
                for key in self._sliderVars:
                    val = getattr(pose, key)
                    self._sliderVars[key].set(val)
                    self._poseVars[key].set(f"{val:.2f}")
            finally:
                self._updatingSliders = False
            self._sendCurrentPoseFromVars()

        root.after(20, lambda: self._scheduleSineUpdate(root))

    def _runCliFallback(self) -> None:
        """Interactive terminal loop if no graphical display is available."""
        print("\n=== Interaktiver Konsolen-Modus ===")
        print("Befehle:")
        print("  a <w0>,<w1>,<w2>,<w3>,<w4>,<w5>  -> Direkte Motorwinkel in rad senden")
        print("  p <surge>,<sway>,<heave>,<roll>,<pitch>,<yaw> -> 6DoF Pose senden")
        print("  brake / accel / left / right / neutral / q\n")

        self._isRunning = True
        while self._isRunning:
            try:
                cmd = input("6DoF> ").strip()
            except (EOFError, KeyboardInterrupt):
                break

            if cmd in ("q", "quit", "exit"):
                break
            if cmd == "neutral":
                print("Gesendet:", self._serialClient.sendNeutral())
            elif cmd == "brake":
                pose = self._kinematics.convertTelemetryToPose(-1.4, 0.0, 0.0, useSmoothing=False)
                print("Gesendet:", self._serialClient.sendAnglesRad(self._kinematics.calculateServoAnglesRad(pose)))
            elif cmd.startswith("a "):
                vals = [float(x) for x in cmd[2:].split(",")]
                if len(vals) == 1:
                    vals = vals * 6
                print("Gesendet:", self._serialClient.sendAnglesRad(vals))
            elif cmd.startswith("p "):
                vals = [float(x) for x in cmd[2:].split(",")]
                pose = PlatformPose(*vals[:6])
                print("Gesendet:", self._serialClient.sendAnglesRad(self._kinematics.calculateServoAnglesRad(pose)))
