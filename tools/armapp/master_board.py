"""Which board reads the master's pots, told apart by its USB chip.

  ESP32-C3 (VID 303A) + 2 x ADS1115: the arm's own board, firmware in src/.
  30-pin ESP32 (CP2102 / CH340 USB chip): pots straight on its ADC1 pins, firmware in master_adc/
  (pio run -e master_adc). It speaks the same "A ..." lines in the same units (26400 = 3.3 V).
"""
from __future__ import annotations

from serial.tools import list_ports

from . import master_filter as mf

C3_VID = 0x303A
BRIDGE_VIDS = {0x10C4, 0x1A86}       # CP2102, CH340

ADS = {"inputs": list(mf.ADS_INPUTS), "source": mf.SOURCE[0], "rails": tuple(mf.RAILS)}
# The ESP32 ADC reads ~0.14 V for anything lower, and tops out a little above 3.1 V.
ADC = {"inputs": ["G36", "G39", "G34", "G35", "G32", "G33", "–"], "source": "ESP32 30 chân",
       "rails": (0.16 / 3.3 * mf.COUNTS_FULL, 3.1 / 3.3 * mf.COUNTS_FULL)}


def find_port(ports=None) -> str:
    """The 30-pin ESP32 if it is plugged in, else the ESP32-C3, else ""."""
    ports = list_ports.comports() if ports is None else ports
    for vids in (BRIDGE_VIDS, {C3_VID}):
        for p in ports:
            if p.vid in vids:
                return p.device
    return ""


def is_adc(port: str, ports=None) -> bool:
    ports = list_ports.comports() if ports is None else ports
    return any(p.device == port and p.vid in BRIDGE_VIDS for p in ports)


def use_port(port: str, ports=None):
    """Set the input names, source name and end-of-travel limits for the board on this port."""
    b = ADC if is_adc(port, ports) else ADS
    mf.ADS_INPUTS[:] = b["inputs"]
    mf.SOURCE[0] = b["source"]
    mf.RAILS[:] = b["rails"]
