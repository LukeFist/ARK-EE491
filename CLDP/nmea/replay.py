#!/usr/bin/env python3
"""
Record and replay - the bus on tape.

Every sentence that goes out can be logged with the moment it went, and a
log can be played back onto the bus at its original timing. Two reasons.
The map team can develop against a recording without the phone, the
scene, or this machine in the room. And a scenario that showed something
worth showing - a close-quarters encounter, a target ageing out - can be
demonstrated again exactly as it happened, which a seeded scene alone
cannot promise once a phone is in the loop.

The format is one sentence per line, with a UTC timestamp in front:

    2026-09-17T21:21:55.550Z !AIVDM,1,1,,B,19O?p2P01@Iu>FHEdkF=nK=DQbRd,0*6A

Plain text on purpose: grep works on it, a spreadsheet opens it, and
cutting a section out with a text editor is a valid edit.

Standalone:  python -m CLDP.nmea.replay FILE [--speed 2]
"""

import argparse
import datetime
import sys
import time

from CLDP.nmea.bus import DEFAULT_HOST, DEFAULT_PORT, Bus


def stamp(when=None):
    """A UTC moment as the log spells it, to the millisecond."""
    when = when or datetime.datetime.now(datetime.timezone.utc)
    return when.strftime("%Y-%m-%dT%H:%M:%S.") + "{:03d}Z".format(
        when.microsecond // 1000)


def parse_line(line):
    """One log line -> (moment, sentence), or None for a blank or a comment."""
    line = line.strip()
    if not line or line.startswith("#"):
        return None
    when, _, sentence = line.partition(" ")
    if not sentence:
        return None
    # fromisoformat only learned the Z suffix in Python 3.11. Spelled out,
    # the same moment reads on the older Python a Raspberry Pi may carry.
    if when.endswith("Z"):
        when = when[:-1] + "+00:00"
    try:
        return datetime.datetime.fromisoformat(when), sentence
    except ValueError:
        return None


class Recorder:
    """A bus tap that writes every sentence, with its moment, to a file."""

    def __init__(self, path):
        self.path = str(path)
        self._file = open(self.path, "a", encoding="ascii", newline="\n")
        self.count = 0

    def __call__(self, line):
        self._file.write(stamp() + " " + line + "\n")
        # Flushed per line, so a run killed halfway still leaves a usable
        # log. At a few dozen lines a second the cost is nothing.
        self._file.flush()
        self.count += 1

    def close(self):
        self._file.close()


def read_log(path):
    """Yield (moment, sentence) from a log, skipping anything unreadable."""
    with open(path, encoding="ascii", errors="replace") as f:
        for line in f:
            parsed = parse_line(line)
            if parsed is not None:
                yield parsed


def replay(path, bus, speed=1.0, sleep=time.sleep, clock=time.monotonic):
    """Play a log back onto the bus, keeping the gaps between sentences.

    speed scales the gaps: 2.0 plays an hour in thirty minutes. The clock
    and sleep are parameters so a test can run a recording in no time at
    all. Yields each (moment, sentence) after it has been sent, so a caller
    can show progress.
    """
    first = None
    started = clock()
    for when, sentence in read_log(path):
        if first is None:
            first = when
        due = started + (when - first).total_seconds() / speed
        delay = due - clock()
        if delay > 0:
            sleep(delay)
        bus.send([sentence])
        yield when, sentence


def main(argv=None):
    ap = argparse.ArgumentParser(
        prog="python -m CLDP.nmea.replay",
        description="Play a recorded NMEA log back onto the bus.")
    ap.add_argument("log")
    ap.add_argument("--speed", type=float, default=1.0)
    ap.add_argument("--host", default=DEFAULT_HOST)
    ap.add_argument("--port", type=int, default=DEFAULT_PORT)
    args = ap.parse_args(argv)
    count = 0
    with Bus(args.host, args.port) as bus:
        print("replaying {} to {} at {:g}x ...".format(
            args.log, bus.address, args.speed), file=sys.stderr)
        try:
            for _when, _line in replay(args.log, bus, args.speed):
                count += 1
        except KeyboardInterrupt:
            pass
    print("replayed {} sentences".format(count), file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
