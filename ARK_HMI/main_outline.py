"""
main_outline.py - Entry point for the structure-only ARK HMI outline.

Same layout as the real HMI (gui.py) but with no data source wired in —
useful for reviewing/tweaking panel layout before real telemetry exists.

Run with:
    python main_outline.py
"""

import sys
import os
import platform


def _is_wsl() -> bool:
    if sys.platform != "linux":
        return False
    try:
        with open("/proc/version", "r") as f:
            return "microsoft" in f.read().lower()
    except OSError:
        return "microsoft" in platform.release().lower()


def _configure_platform():
    if _is_wsl() and not os.environ.get("QT_QPA_PLATFORM"):
        if os.environ.get("WAYLAND_DISPLAY"):
            os.environ["QT_QPA_PLATFORM"] = "wayland"


_configure_platform()

from PyQt5.QtWidgets import QApplication
from gui_outline import OutlineWindow


def main():
    app = QApplication(sys.argv)
    app.setApplicationName("ARK HMI (Outline)")

    devnull = open(os.devnull, 'w')
    saved_stderr_fd = os.dup(2)
    os.dup2(devnull.fileno(), 2)
    try:
        window = OutlineWindow()
        window.show()
    finally:
        os.dup2(saved_stderr_fd, 2)
        os.close(saved_stderr_fd)
        devnull.close()

    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
