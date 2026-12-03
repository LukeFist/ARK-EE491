"""The full run recording: run_<time>.jsonl beside the helm's CSVs, one JSON object a line.

Line kinds (the format the replay tool reads):

    {"kind":"header","wall":<epoch s>,"t":<monotonic>,"argv":[...],"settings":{...}}
    {"kind":"state","wall":...,"t":...,"state":{...}}         every tick: /api/state without "track"
    {"kind":"post","wall":...,"t":...,"path":...,"body":...,"code":...,"reply":...,"client":...}
    {"kind":"ais","wall":...,"t":...,"targets":[...]}          the L4 AIS targets as received, when they change
    {"kind":"detection","wall":...,"t":...,"frame_id":...,"detection":{...},"sighting":{...},"used":...}

The tick and the API handlers only put a line on a bounded queue (a full queue drops the
line and counts it). One writer thread writes, flushes every FLUSH_S and calls os.fsync
every FSYNC_S. Nothing here raises into the caller: a failure is counted, and after
MAX_FAILURES failures, or any write error, the recorder switches itself off.
"""

import dataclasses
import json
import os
import queue
import threading
import time

QUEUE_LINES = 2000    # about 3 minutes of ticks at 10 a second plus heartbeats
FLUSH_S = 1.0
FSYNC_S = 2.0         # a battery cut loses at most about this much
MAX_FAILURES = 20
_STOP = object()


def plain(obj):
    """A dataclass as a dict, anything else as it is; repr when asdict fails."""
    try:
        if dataclasses.is_dataclass(obj) and not isinstance(obj, type):
            return dataclasses.asdict(obj)
        json.dumps(obj)
        return obj
    except Exception:
        return repr(obj)


def dumps(obj):
    return json.dumps(obj, default=repr)


class Recorder:
    def __init__(self, path, header=None):
        self.path = str(path)
        self.lines = 0
        self.dropped = 0
        self.failures = 0
        self.error = None
        self.on = False
        self.build_ms = None      # building and encoding the last state line, set by the Station
        self.q = queue.Queue(maxsize=QUEUE_LINES)
        self.thread = None
        try:
            self.f = open(self.path, "a", encoding="utf-8")
        except OSError as e:
            self.error = f"{type(e).__name__}: {e}"
            return
        self.on = True
        self.thread = threading.Thread(target=self._run, name="recorder", daemon=True)
        self.thread.start()
        if header is not None:
            self.put(header)

    def put(self, obj):
        """Queue one line: a dict, or a JSON string already encoded. Never raises, never blocks."""
        if not self.on:
            return
        try:
            line = obj if isinstance(obj, str) else dumps(obj)
            self.q.put_nowait(line)
        except queue.Full:
            self.dropped += 1
        except Exception as e:
            self.fail(e)

    def fail(self, e):
        try:
            self.failures += 1
            self.error = f"{type(e).__name__}: {e}"
            if self.failures >= MAX_FAILURES:
                self.on = False
        except Exception:
            self.on = False

    def _run(self):
        last_flush = last_sync = time.monotonic()
        while True:
            try:
                line = self.q.get(timeout=0.5)
            except queue.Empty:
                line = None
            if line is _STOP:
                break
            try:
                if line is not None:
                    self.f.write(line + "\n")
                    self.lines += 1
                now = time.monotonic()
                if now - last_flush >= FLUSH_S:
                    self.f.flush()
                    last_flush = now
                if now - last_sync >= FSYNC_S:
                    os.fsync(self.f.fileno())
                    last_sync = now
            except Exception as e:
                self.error = f"writing: {type(e).__name__}: {e}"
                self.on = False
                break
        try:
            self.f.flush()
            os.fsync(self.f.fileno())
        except Exception:
            pass
        try:
            self.f.close()
        except Exception:
            pass

    def close(self, timeout=3.0):
        """Write what is queued, flush, fsync and close."""
        self.on = False
        if self.thread is None:
            return
        try:
            self.q.put(_STOP, timeout=timeout)
        except Exception:
            pass
        self.thread.join(timeout)

    def snapshot(self):
        return {"file": self.path, "on": self.on, "lines": self.lines, "dropped": self.dropped,
                "failures": self.failures, "error": self.error, "build_ms": self.build_ms}
