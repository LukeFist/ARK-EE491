"""
main.py - Entry point for the ARK HMI Ground Control Station.

Run with:
    python main.py

Requirements:
    pip install PyQt5
    pip install opencv-python   (when adding live video)
"""

import sys
import os
import platform


def _is_wsl() -> bool:
    """True when running under WSL. /proc/version is only readable on Linux,
    so we guard the open; on native Windows/macOS it's simply not WSL."""
    if sys.platform != "linux":
        return False
    try:
        with open("/proc/version", "r") as f:
            return "microsoft" in f.read().lower()
    except OSError:
        return "microsoft" in platform.release().lower()


def _configure_platform():
    """Auto-detect environment and set the correct Qt platform plugin."""
    if _is_wsl() and not os.environ.get("QT_QPA_PLATFORM"):
        # WSLg (Win11) provides Wayland; fall back to xcb if the user has
        # configured an X server. Leaving QT_QPA_PLATFORM unset lets Qt pick
        # the best available — so we only set it if Wayland is clearly there.
        if os.environ.get("WAYLAND_DISPLAY"):
            os.environ["QT_QPA_PLATFORM"] = "wayland"


_configure_platform()

from PyQt5.QtWidgets import QApplication
from gui import MainWindow


def main():
    app = QApplication(sys.argv)
    app.setApplicationName("ARK HMI")

    # Suppress low-level graphics driver warnings during Qt window creation
    # (libEGL / MESA noise in WSL). Wrapped in try/finally so errors are never
    # permanently hidden — stderr is always restored before app.exec_().
    devnull = open(os.devnull, 'w')
    saved_stderr_fd = os.dup(2)
    os.dup2(devnull.fileno(), 2)
    try:
        window = MainWindow()
        window.show()
    finally:
        os.dup2(saved_stderr_fd, 2)
        os.close(saved_stderr_fd)
        devnull.close()

    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
