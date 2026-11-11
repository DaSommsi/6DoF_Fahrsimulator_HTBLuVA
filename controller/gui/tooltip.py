"""Lightweight hover tooltip and inline info badge widgets for Tkinter."""

import tkinter as tk
from tkinter import ttk


class HoverToolTip:
    """
    Displays a clean, technical tooltip popup next to a widget when hovered.
    Explains parameters and controls without cluttering the main layout.
    """

    def __init__(self, widget: tk.Widget, text: str):
        self._widget = widget
        self._text = text
        self._tipWindow = None

        self._widget.bind("<Enter>", self._onEnter, add="+")
        self._widget.bind("<Leave>", self._onLeave, add="+")

    def _onEnter(self, _event=None) -> None:
        """Creates and positions the tooltip window near the widget."""
        if self._tipWindow is not None or not self._text:
            return

        xPos = self._widget.winfo_rootx() + 18
        yPos = self._widget.winfo_rooty() + self._widget.winfo_height() + 4

        self._tipWindow = tw = tk.Toplevel(self._widget)
        tw.wm_overrideredirect(True)
        tw.wm_geometry(f"+{xPos}+{yPos}")

        label = tk.Label(
            tw,
            text=self._text,
            justify="left",
            background="#1e293b",
            foreground="#f8fafc",
            relief="solid",
            borderwidth=1,
            font=("Segoe UI", 9),
            padx=8,
            pady=5,
            wraplength=360,
        )
        label.pack()

    def _onLeave(self, _event=None) -> None:
        """Destroys the tooltip window when the mouse leaves the widget."""
        if self._tipWindow is not None:
            self._tipWindow.destroy()
            self._tipWindow = None


def createInfoBadge(parent: tk.Widget, tooltipText: str) -> ttk.Label:
    """
    Creates a compact '[?]' indicator label that shows tooltipText on hover.
    """
    badge = ttk.Label(
        parent,
        text="[?]",
        foreground="#0284c7",
        cursor="question_arrow",
        font=("Segoe UI", 8, "bold"),
    )
    HoverToolTip(badge, tooltipText)
    return badge
