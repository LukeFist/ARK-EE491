#!/usr/bin/env python3
"""
Our own AIS reports, made from own ship, for as long as no transceiver does.

A Class B transceiver reports its own position and identity to the host as
!AIVDO: type 18 for where it is, type 24 parts A and B for who it is. Until
the B921 is fitted nothing says those, so the HMI, a chart plotter and
navigation have no AIS picture of ARK. This makes the same sentences from
what own ship already knows (the Pixhawk's fix and heading, and the identity
in OwnShipConfig), on the schedule a Class B unit keeps.

DISPLAY ONLY. These go onto the NMEA bus and nowhere else. Nothing here
drives a radio, and the identity is a placeholder (see OwnShipConfig): it
must never be transmitted. The moment a real transceiver's own !AIVDO is
heard, this goes quiet for good and the real one speaks for us (the Runner
decides that, since it sees which lines came from a device).

Without a fix, position, speed and course go out as not available, the
way a real unit keeps announcing itself rather than falling silent.
"""

from CLDP.nmea import ais

TALKER = "AIVDO"


class OwnAIS:
    """!AIVDO type 18 and 24 for own ship, as a Class B unit would send them.

    every_s replaces the Class B position schedule (30 s moving, 3 min at
    rest) with a fixed one, for a display that should not wait minutes.
    """

    def __init__(self, every_s=None):
        self.every_s = every_s
        self.silenced = False       # a real transceiver has been heard
        self.sent = 0
        self._next_position = None
        self._next_static = None

    def due(self, own, now):
        """The sentences owed by now, or [] once silenced."""
        if self.silenced:
            return []
        out = []
        if self._next_static is None or now >= self._next_static:
            out += ais.generate_type24(self._static(own), talker=TALKER)
            self._next_static = now + ais.STATIC_INTERVAL_S
        if self._next_position is None or now >= self._next_position:
            out += ais.generate_type18(self._position(own, now),
                                       talker=TALKER)
            self._next_position = now + self._interval(own)
        self.sent += len(out)
        return out

    def _interval(self, own):
        if self.every_s is not None:
            return self.every_s
        return ais.class_b_interval(own.sog if own.has_fix() else None)

    @staticmethod
    def _static(own):
        c = own.config
        return dict(mmsi=c.mmsi, shipname=c.name, callsign=c.callsign,
                    ship_type=c.ship_type, to_bow=c.to_bow,
                    to_stern=c.to_stern, to_port=c.to_port,
                    to_starboard=c.to_starboard, vendor_id=c.vendor_id,
                    unit_model=c.unit_model, serial=c.serial,
                    channel=c.channel)

    @staticmethod
    def _position(own, now):
        c = own.config
        fixed = own.has_fix()
        heading = own.heading
        return dict(
            mmsi=c.mmsi, channel=c.channel,
            lat=own.lat if fixed else None,
            lon=own.lon if fixed else None,
            sog=own.sog if fixed else None,
            cog=own.cog if fixed else None,
            heading=None if heading is None else int(round(heading)) % 360,
            # One bit: 1 means the fix is good to 10 m.
            pos_accuracy=int(fixed and own.accuracy_m is not None
                             and own.accuracy_m <= 10.0),
            timestamp=int(now) % 60 if fixed else None)
