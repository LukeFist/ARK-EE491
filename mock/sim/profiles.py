#!/usr/bin/env python3
"""
Static look-up tables for random vessels.

A random ship should look like it came off a real registry, not out of a
random number generator: a flag state that exists, a name a shipping line
might have chosen, a destination that is a port, and a hull whose size
matches what the ship does. These tables are where that comes from.
"""

import random

# Maritime Identification Digits for a few flag states, so a random MMSI looks
# like it belongs to a real country instead of being pure noise.
MID_POOL = [366, 367, 368, 316, 232, 235, 244, 257, 273, 477, 538, 636]

NAME_FIRST = ["ATLANTIC", "PACIFIC", "NORTHERN", "SOUTHERN", "GRAND", "ROYAL",
              "SILVER", "GOLDEN", "IRON", "BLUE", "MORNING", "EVENING", "STAR",
              "OCEAN", "CAPE", "LADY", "GREEN", "WESTERN"]

NAME_SECOND = ["VOYAGER", "TRADER", "PIONEER", "EXPLORER", "MARINER", "HARVEST",
               "SPIRIT", "GLORY", "DAWN", "BREEZE", "TIDE", "EAGLE", "FALCON",
               "HORIZON", "PROVIDENCE", "ENDEAVOUR", "LEGACY", "SENTINEL"]

PORTS = ["NEW YORK", "ROTTERDAM", "SINGAPORE", "HOUSTON", "LOS ANGELES",
         "SHANGHAI", "HAMBURG", "SANTOS", "DURBAN", "PANAMA", "NORFOLK",
         "SAVANNAH", "ANTWERP", "BUSAN", "VALENCIA"]

# Hull dimensions and draught that actually match the vessel type, so a tug
# does not come out 300 metres long.
TYPE_PROFILE = {
    30: (15, 60, 5, 12),      # fishing
    36: (8, 25, 3, 7),        # sailing
    37: (8, 40, 3, 9),        # pleasure craft
    50: (15, 30, 5, 9),       # pilot vessel
    52: (20, 45, 8, 14),      # tug
    60: (50, 330, 10, 40),    # passenger
    70: (90, 300, 14, 45),    # cargo
    80: (100, 330, 16, 60),   # tanker
    90: (20, 120, 6, 20),     # other
}


def imo_number(rng=random):
    """A 7-digit IMO number with a correct check digit.

    The first six digits are weighted 7,6,5,4,3,2; the last digit of that sum
    is the seventh digit. Real registries enforce this, and some decoders flag
    numbers that fail it.
    """
    digits = [rng.randint(0, 9) for _ in range(6)]
    digits[0] = rng.choice([8, 9])
    check = sum(d * w for d, w in zip(digits, (7, 6, 5, 4, 3, 2))) % 10
    return int("".join(map(str, digits)) + str(check))


def random_callsign(rng=random):
    """A plausible call sign: a national prefix letter plus a short suffix."""
    prefix = rng.choice("WKNCGDEFHIJLMOPRSTUVXYZ")
    body = "".join(rng.choice("ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789")
                   for _ in range(rng.randint(3, 5)))
    return prefix + body
