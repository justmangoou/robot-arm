"""Robot arm control app (desktop, Python + PySide6), with Xbox controller support.

Run:  python tools/arm_app.py            (VS Code task "Arm app")
      python tools/arm_app.py --port COM4
Needs: pip install pyside6 numpy pyserial
Only one program can hold the serial port: close arm_bridge.py / the Serial Monitor first, and
close this app before `pio run -t upload`.
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from armapp.main_window import main  # noqa: E402

if __name__ == "__main__":
    sys.exit(main())
