"""Colours (same tokens as the web page) and the Qt stylesheet. Follows the Windows light/dark
setting."""
from __future__ import annotations

import os

from PySide6.QtCore import Qt
from PySide6.QtGui import QColor, QGuiApplication, QPalette

LIGHT = {
    "bg": "#f4f6f8", "card": "#ffffff", "text": "#1d2733", "muted": "#66727f", "line": "#dde3e9",
    "accent": "#1769d1", "ok": "#1f8a4c", "warn": "#c0392b", "pump": "#e67e22",
    "link": "#3b4a5a", "joint": "#e67e22", "ghost": "#c9d2dc", "floor": "#aab5c0", "ws": "#1769d1",
}
DARK = {
    "bg": "#12161b", "card": "#1b2128", "text": "#e6ebf0", "muted": "#97a3af", "line": "#2c343d",
    "accent": "#5aa2ff", "ok": "#4cc283", "warn": "#ff6b5e", "pump": "#f0a050",
    "link": "#c3cfdb", "joint": "#f0a050", "ghost": "#33404d", "floor": "#4a5662", "ws": "#5aa2ff",
}


def is_dark() -> bool:
    forced = os.environ.get("ARM_THEME", "").lower()  # "dark" / "light" to override Windows
    if forced in ("dark", "light"):
        return forced == "dark"
    try:
        return QGuiApplication.styleHints().colorScheme() == Qt.ColorScheme.Dark
    except AttributeError:
        return False


def palette() -> QPalette:
    """Palette for the Fusion style, so parts the stylesheet doesn't cover (spin arrows,
    scrollbars, combo arrows, menus) follow the theme too."""
    t = tokens()
    p = QPalette()
    roles = {
        QPalette.Window: t["bg"], QPalette.WindowText: t["text"], QPalette.Base: t["bg"],
        QPalette.AlternateBase: t["card"], QPalette.Text: t["text"], QPalette.Button: t["card"],
        QPalette.ButtonText: t["text"], QPalette.Highlight: t["accent"], QPalette.HighlightedText: "#ffffff",
        QPalette.ToolTipBase: t["card"], QPalette.ToolTipText: t["text"], QPalette.PlaceholderText: t["muted"],
        QPalette.Mid: t["line"], QPalette.Dark: t["line"], QPalette.Light: t["card"], QPalette.Midlight: t["line"],
    }
    for role, col in roles.items():
        p.setColor(role, QColor(col))
    for role in (QPalette.WindowText, QPalette.Text, QPalette.ButtonText):
        p.setColor(QPalette.Disabled, role, QColor(t["muted"]))
    return p


def tokens() -> dict:
    return DARK if is_dark() else LIGHT


def qc(name: str, alpha: float = 1.0) -> QColor:
    c = QColor(tokens()[name])
    c.setAlphaF(alpha)
    return c


import sys as _sys
if _sys.platform == "darwin":
    UI_FONT, MONO_FONT = '".AppleSystemUIFont", "Helvetica Neue"', "Menlo"
elif _sys.platform == "win32":
    UI_FONT, MONO_FONT = '"Segoe UI"', "Consolas"
else:
    UI_FONT, MONO_FONT = '"Noto Sans", "DejaVu Sans"', '"DejaVu Sans Mono"'
UI_FAMILY = UI_FONT.split(",")[0].strip('"')


def stylesheet() -> str:
    t = tokens()
    return f"""
    QWidget {{ background: {t['bg']}; color: {t['text']}; font-family: {UI_FONT}; font-size: 13px; }}
    QScrollArea, QScrollArea > QWidget > QWidget {{ border: 0; }}
    QFrame#card {{ background: {t['card']}; border: 1px solid {t['line']}; border-radius: 10px; }}
    QFrame#card QWidget {{ background: transparent; }}
    QLabel#h1 {{ font-size: 20px; font-weight: 700; }}
    QLabel#h2 {{ font-size: 11px; font-weight: 600; color: {t['muted']}; letter-spacing: 1px; }}
    QLabel#note, QCheckBox#note {{ font-size: 11px; color: {t['muted']}; }}
    QLabel#lim {{ font-size: 11px; color: {t['muted']}; }}
    QLabel#good {{ color: {t['ok']}; font-weight: 600; }}
    QLabel#bad {{ color: {t['warn']}; font-weight: 600; }}
    QLabel#status {{ color: {t['muted']}; }}
    QLabel#statusOn {{ color: {t['ok']}; font-weight: 600; }}
    QPushButton {{ background: {t['card']}; border: 1px solid {t['line']}; border-radius: 7px;
                   padding: 5px 12px; color: {t['text']}; }}
    QPushButton:hover:!disabled {{ border-color: {t['accent']}; }}
    QPushButton:disabled {{ color: {t['muted']}; }}
    QPushButton[kind="primary"] {{ background: {t['accent']}; border-color: {t['accent']}; color: white; }}
    QPushButton[kind="danger"] {{ color: {t['warn']}; border-color: {t['warn']}; }}
    QPushButton[on="true"] {{ background: {t['pump']}; border-color: {t['pump']}; color: white; }}
    QPushButton#nudge {{ padding: 3px 0; min-width: 30px; max-width: 34px; }}
    QLineEdit, QDoubleSpinBox, QSpinBox, QComboBox {{
        background: {t['bg']}; border: 1px solid {t['line']}; border-radius: 6px; padding: 3px 6px; }}
    QLineEdit:focus, QDoubleSpinBox:focus, QSpinBox:focus {{ border-color: {t['accent']}; }}
    QLineEdit#val {{ font-weight: 600; }}
    QLineEdit#valOff {{ color: {t['muted']}; }}
    QComboBox QAbstractItemView {{ background: {t['card']}; selection-background-color: {t['accent']}; }}
    QPlainTextEdit {{ background: {t['bg']}; border: 1px solid {t['line']}; border-radius: 7px;
                      font-family: {MONO_FONT}; font-size: 12px; }}
    QSlider::groove:horizontal {{ height: 6px; background: {t['line']}; border-radius: 3px; }}
    QSlider::sub-page:horizontal {{ background: {t['accent']}; border-radius: 3px; }}
    QSlider::handle:horizontal {{ background: {t['accent']}; width: 16px; height: 16px; margin: -6px 0;
                                  border-radius: 8px; }}
    QSlider::handle:horizontal:disabled {{ background: {t['muted']}; }}
    QCheckBox::indicator {{ width: 14px; height: 14px; border: 1px solid {t['muted']}; border-radius: 3px;
                            background: {t['card']}; }}
    QCheckBox::indicator:checked {{ background: {t['accent']}; border-color: {t['accent']}; }}
    QToolButton {{ border: 0; color: {t['muted']}; font-size: 12px; }}
    QFrame#poseRow {{ border: 1px solid {t['line']}; border-radius: 8px; }}
    QFrame#sep {{ background: {t['line']}; max-height: 1px; min-height: 1px; }}
    """
