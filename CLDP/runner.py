#!/usr/bin/env python3
"""
The one loop the subsystem runs.

Every step: whatever each device has said since the last step goes on the
bus exactly as it was sent, own ship reads its GNSS and !AIVDO back off the
bus, and a receiver decodes the !AIVDM traffic going past. Nothing is made
up here. Every sentence came from a device.

    GNSS module  (M9N)  --- $GN... ----------\\
    AIS unit    (B921)  --- !AIVDM !AIVDO ----+--> bus (UDP 10110) --> map, nav, GUI
                                              |
                                              +--> receiver -> decoded targets
                                                                  |
                                  own ship (from the bus) + targets -> the display

A device is a feed: anything with drain() handing back the lines it has
said since it was last asked. SerialNMEA is the real one. The mock devices
in mock/ serve the same lines over TCP, which SerialNMEA reads as it would
a serial port, so the loop cannot tell a mock from the hardware.

The display is built from the receiver's decode of the bus rather than
from any device's internals, so the picture on screen is the picture a
listener on the network would build.
"""

import time

from CLDP.nav import readout
from CLDP.nav.receiver import AISReceiver


class Runner:
    """Devices, own ship and receiver, wired to one bus, stepped together."""

    def __init__(self, bus, own, feeds=(), receiver=None, own_ais=None):
        self.bus = bus
        self.own = own
        # Anything with drain(): serial devices, read every step because
        # they talk when they like rather than when asked.
        self.feeds = list(feeds)
        self.receiver = AISReceiver() if receiver is None else receiver
        # Our own !AIVDO, made from own ship until a transceiver makes it
        # (own_ais.py). None: only a device's !AIVDO goes out.
        self.own_ais = own_ais
        self._now = None
        # Everything that goes out is also decoded coming back. The tap
        # fires whether or not the datagram made it onto the network, so
        # the display works with no network at all.
        bus.tap(self._heard)

    def _heard(self, line):
        self.receiver.consume(line, self._now)

    def step(self, now=None):
        now = time.time() if now is None else now
        self._now = now
        for feed in self.feeds:
            self._ingest(feed.drain(), now)
        self.own.expire(now)
        if self.own_ais is not None:
            # Straight to the bus: own ship already knows all of this, and
            # must not take our own report for a transceiver's.
            self.bus.send(self.own_ais.due(self.own, now))

    def _ingest(self, lines, now):
        """Put lines on the bus, and let own ship read them there.

        Own ship reads the bus, not the device: the same path any other
        listener's copy takes. It ignores what is not its business.
        """
        self.bus.send(lines)
        for line in lines:
            if (self.own_ais is not None and not self.own_ais.silenced
                    and line[3:6] == "VDO"):
                self.own_ais.silenced = True     # a real transceiver speaks
            self.own.consume(line, now)

    def targets(self, now=None):
        """The decoded targets, aged out - what a listener would be holding."""
        return self.receiver.targets(self._now if now is None else now)

    def picture(self, now=None):
        """Decoded targets ranged and sorted against our own position."""
        return self.own.picture(self.targets(now))

    def readout(self, now=None, radius_nm=None, speed_source=None):
        """The picture as text. A radio has no range limit of ours to quote,
        so radius_nm is only for a caller that knows one."""
        return readout.render(self.own, self.picture(now), radius_nm, now,
                              speed_source, heard=len(self.targets(now)))
