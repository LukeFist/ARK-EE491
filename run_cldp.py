#!/usr/bin/env python3
"""
Launcher for the ARK CLDP subsystem - the program that
runs on the Pi.

Lives at the repository root so that CLDP is importable with
nothing installed and nothing added to PYTHONPATH.

Run:  python3 run_cldp.py --gps PORT --ais PORT     read the devices
      python3 run_cldp.py -h                        every option

Without the hardware, start the mock devices first (python3 -m mock) and
give it the socket:// ports they print.
"""

import sys

from CLDP.headless import main

if __name__ == "__main__":
    sys.exit(main())
