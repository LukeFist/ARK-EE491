#!/usr/bin/env python3
"""
Checks on the tape: what is recorded can be read back, and a replay keeps
the gaps between sentences.

Run:  python -m pytest CLDP/tests/test_replay.py
"""

import datetime

from CLDP.nmea import gnss
from CLDP.nmea.replay import (
    Recorder, parse_line, read_log, replay, stamp)
from CLDP.nmea.sentence import is_valid

LINES = [gnss.hdt(91.0),
         "!AIVDM,1,1,,B,B52K>;h00Fc>jpUlNV@ikwpUoP06,0*4F",
         gnss.gpvtg(94.2, 6.4)]


class FakeBus:
    def __init__(self):
        self.lines = []

    def send(self, sentences):
        self.lines += list(sentences)


def test_recorder_writes_readable_lines(tmp_path):
    path = tmp_path / "run.nmea"
    recorder = Recorder(path)
    for line in LINES:
        recorder(line)
    recorder.close()
    assert recorder.count == 3
    back = list(read_log(path))
    assert [sentence for _when, sentence in back] == LINES
    assert all(is_valid(sentence) for _when, sentence in back)
    when = back[0][0]
    assert when.tzinfo is not None
    now = datetime.datetime.now(datetime.timezone.utc)
    assert abs((now - when).total_seconds()) < 5


def test_log_lines_are_plain_text():
    when = datetime.datetime(2026, 9, 17, 21, 21, 55, 550000,
                             tzinfo=datetime.timezone.utc)
    assert stamp(when) == "2026-09-17T21:21:55.550Z"
    assert parse_line(stamp(when) + " " + LINES[0]) == (when, LINES[0])
    # Blank lines, comments and junk are skipped, not fatal.
    assert parse_line("") is None
    assert parse_line("# a note from whoever cut this log") is None
    assert parse_line("not a timestamp !AIVDM,...") is None
    assert parse_line("2026-09-17T21:21:55.550Z") is None


def test_replay_keeps_the_gaps(tmp_path):
    base = datetime.datetime(2026, 9, 17, 21, 0, 0,
                             tzinfo=datetime.timezone.utc)
    path = tmp_path / "run.nmea"
    path.write_text("\n".join(
        stamp(base + datetime.timedelta(seconds=s)) + " " + line
        for s, line in zip((0, 1, 3), LINES)) + "\n")

    clock = [100.0]
    slept = []

    def sleep(seconds):
        slept.append(round(seconds, 6))
        clock[0] += seconds

    bus = FakeBus()
    played = list(replay(path, bus, sleep=sleep, clock=lambda: clock[0]))
    assert bus.lines == LINES and len(played) == 3
    assert slept == [1.0, 2.0]

    # Twice the speed, half the waiting.
    bus, slept[:] = FakeBus(), []
    list(replay(path, bus, speed=2.0, sleep=sleep, clock=lambda: clock[0]))
    assert bus.lines == LINES and slept == [0.5, 1.0]
