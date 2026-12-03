"""Navigation feedback: is the vessel doing what it was asked?

Every tick it looks at the fix and the NavCommand and answers: has the vessel
reached the heading, is it closing on the waypoint, how far off the leg is it.
That goes to the HMI as progress and alerts (L6). Two cases change the
command itself: a stale fix and a stall both turn the speed request into
STOP, and nothing abandons a waypoint by itself.
"""

import time
from collections import deque
from dataclasses import dataclass

from arknav.guidance import AUTO, STOP, wrap180


@dataclass
class ProgressParams:
    heading_tol_deg: float     # inside this the heading counts as reached
    heading_hold_s: float      # for this long
    heading_timeout_s: float   # not reached this long after the command moved: warn
    progress_window_s: float   # closing is judged over this window
    progress_min_m: float      # the range must fall at least this much per window
    stall_windows: int         # this many windows not closing, heading reached: stalled
    xte_alert_m: float         # ER13: cross track error past this alerts; operator set
    fix_stale_s: float         # a fix older than this is no fix


# Every number here is UNCONFIRMED, see OPEN_ITEMS.md.
ROVER = ProgressParams(heading_tol_deg=5.0, heading_hold_s=1.0, heading_timeout_s=15.0,
                       progress_window_s=5.0, progress_min_m=0.10, stall_windows=3,
                       xte_alert_m=0.30, fix_stale_s=1.0)
# GPS about once a second and a compass about twice a second: a fix is routinely
# about 1 s old, so stale is two missed fixes, not one.
ROVER_GPS = ProgressParams(heading_tol_deg=10.0, heading_hold_s=1.0, heading_timeout_s=20.0,
                           progress_window_s=10.0, progress_min_m=0.5, stall_windows=3,
                           xte_alert_m=3.0, fix_stale_s=2.5)
SEA = ProgressParams(heading_tol_deg=10.0, heading_hold_s=10.0, heading_timeout_s=120.0,
                     progress_window_s=60.0, progress_min_m=5.0, stall_windows=3,
                     xte_alert_m=50.0, fix_stale_s=5.0)

MAX_ALERTS = 20


def utc_now():
    return time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())


class ProgressMonitor:
    def __init__(self, params=ROVER):
        self.params = params
        self.alerts = []      # latest MAX_ALERTS raised, {level, code, text, time_utc}
        self.active = set()   # codes whose condition holds now
        self.reset()

    def reset(self):
        """A new target, route, resume or override off: judge progress afresh."""
        self.history = deque()     # (t, range_m)
        self.window_start = None
        self.not_closing = 0
        self.closing = None
        self.closing_speed = None
        self.stalled = False
        self.reached_since = None
        self.heading_reached = False
        self.last_heading_cmd = None
        self.cmd_changed_at = None
        self.warned_heading = False
        self.index = None
        for code in ("stalled", "heading_not_reached"):
            self.active.discard(code)

    def raise_alert(self, level, code, text):
        self.alerts.append({"level": level, "code": code, "text": text, "time_utc": utc_now()})
        del self.alerts[:-MAX_ALERTS]

    def hold(self, code, on, level, text):
        """Raise an alert when a condition starts; forget it when it ends."""
        if on and code not in self.active:
            self.active.add(code)
            self.raise_alert(level, code, text)
        elif not on:
            self.active.discard(code)

    def stale(self, now, fix):
        """No position at all, or one older than fix_stale_s."""
        return fix.lat is None or (fix.t is not None and now - fix.t > self.params.fix_stale_s)

    def update(self, now, fix, cmd, guidance):
        """Judge this tick; returns the command, with STOP forced on a stale fix or a stall."""
        p = self.params
        if cmd.mode != AUTO or guidance.target is None:
            return cmd
        stale = self.stale(now, fix)
        self.hold("fix_stale", stale, "critical", f"no fresh position or heading for {p.fix_stale_s:g} s")
        if stale:
            cmd.speed_request, cmd.heading_cmd_deg_true, cmd.heading_error_deg = STOP, None, None
            return cmd

        ev = guidance.events
        if ev.passed:
            self.raise_alert("info", "waypoint_passed", f"passed waypoint {guidance.index} by {ev.miss_m:.2f} m")
        if ev.replan:
            self.raise_alert("info", "replan", "crossed the waypoint line too far out; new leg from here")
        if ev.passed or ev.reached or guidance.index != self.index:
            self.reset()
            self.index = guidance.index
        if guidance.status != "underway":
            return cmd

        if cmd.heading_cmd_deg_true is not None and (
                self.last_heading_cmd is None
                or abs(wrap180(cmd.heading_cmd_deg_true - self.last_heading_cmd)) > p.heading_tol_deg):
            self.last_heading_cmd = cmd.heading_cmd_deg_true
            self.cmd_changed_at = now
            self.warned_heading = False
        err = cmd.heading_error_deg
        if err is not None and abs(err) <= p.heading_tol_deg:
            self.reached_since = now if self.reached_since is None else self.reached_since
        else:
            self.reached_since = None
        self.heading_reached = self.reached_since is not None and now - self.reached_since >= p.heading_hold_s
        if self.heading_reached:
            self.cmd_changed_at = None
        late = self.cmd_changed_at is not None and now - self.cmd_changed_at > p.heading_timeout_s
        self.hold("heading_not_reached", late, "warn",
                  f"heading not within {p.heading_tol_deg:g} deg after {p.heading_timeout_s:g} s")

        self.hold("off_track", guidance.cross_track_m is not None and abs(guidance.cross_track_m) > p.xte_alert_m,
                  "warn", f"more than {p.xte_alert_m:g} m off the planned line")

        self.history.append((now, guidance.range_m))
        if self.window_start is None:
            self.window_start = now
        if now - self.window_start >= p.progress_window_s:
            old = next(r for t, r in self.history if t >= self.window_start)
            fell = old - guidance.range_m
            self.closing = fell >= p.progress_min_m
            self.closing_speed = fell / (now - self.window_start)
            moving_on = self.heading_reached and guidance.range_m > guidance.params.accept_radius_m
            self.not_closing = 0 if self.closing or not moving_on else self.not_closing + 1
            self.window_start = now
            while self.history and self.history[0][0] < now:
                self.history.popleft()
            if self.not_closing >= p.stall_windows and not self.stalled:
                self.stalled = True
                self.hold("stalled", True, "critical", "not closing on the waypoint; resume or send a new one")
        if self.stalled:
            cmd.speed_request = STOP
        return cmd

    def snapshot(self, guidance, cmd):
        status = "stalled" if self.stalled else guidance.status
        if "fix_stale" in self.active:
            status = "no_fix"
        eta = None
        if self.closing and self.closing_speed and guidance.range_m is not None:
            eta = guidance.range_m / self.closing_speed
        return {
            "status": status,
            "waypoint_index": guidance.index,
            "waypoint_count": len(guidance.route),
            "range_m": guidance.range_m,
            "bearing_deg_true": guidance.bearing_deg_true,
            "cross_track_m": guidance.cross_track_m,
            "heading_cmd_deg_true": cmd.heading_cmd_deg_true if cmd else None,
            "heading_error_deg": cmd.heading_error_deg if cmd else None,
            "heading_reached": self.heading_reached,
            "closing": self.closing,
            "speed_request": cmd.speed_request if cmd else None,
            "miss_m": guidance.last_miss_m,
            "eta_s": eta,
            "xte_alert_m": self.params.xte_alert_m,
            "active_alerts": sorted(self.active),
        }
