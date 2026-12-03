"""
MOCK ONLY - everything in this folder is fake, and none of it is needed on
the rover.

Stand-ins for hardware that is not connected yet, and the simulation that
feeds them:

    python3 -m mock           the GPS, AIS transceiver and ESP32 driver
                              board on TCP ports, for the main program
                              (run_cldp.py) to read as if they were real
    python -m mock.ui.app     the desktop demo: phone GPS, simulated
                              traffic, and the contact table, in a window

The main program never imports anything from here. Once the hardware is
in, delete this folder and it keeps working.
"""
