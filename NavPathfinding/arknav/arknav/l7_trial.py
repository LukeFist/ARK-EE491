"""Try the L7 calls on a running helm, the way Ben's HMI would make them.

    python3 -m arknav.l7_trial                                   # the rover, helm started with --api-only
    python3 -m arknav.l7_trial --base http://127.0.0.1:8899      # a dry helm on the Mac

The rover drives three 0.8 m hops ahead, so clear about 2.5 m. Ctrl C on the helm is the emergency stop.
"""
import argparse
import json
import time
import urllib.error
import urllib.request

BASE = "http://rover.tail965f1e.ts.net:8833"   # set from --base in main


def call(path, body=None):
    req = urllib.request.Request(BASE + path, method="GET" if body is None else "POST",
                                 data=None if body is None else json.dumps(body).encode(),
                                 headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=3) as r:
            return r.status, json.loads(r.read())
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read() or b"{}")


def state():
    return call("/api/state")[1]


def show(label):
    s = state()
    p = s["progress"]
    print(f"  {label}: mode {s['mode']} latched {s['latched']} ({s['latch_reason']}) v {s['v']:.2f} "
          f"status {p['status']} range {p['range_m']}")
    return s


def check(name, ok):
    print(("PASS " if ok else "FAIL ") + name)


def wait_done(limit):
    end = time.time() + limit
    while time.time() < end:
        s = state()
        if s["progress"]["status"] in ("arrived", "passed") and abs(s["v"]) < 0.01:
            return s
        time.sleep(0.25)
    return state()


def main():
    global BASE
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--base", default=BASE, help="helm address")
    BASE = ap.parse_args().base

    print("A. latched stop and resume")
    print("  target", call("/api/target", {"ahead_m": 0.8}))
    time.sleep(1.0)
    print("  stop", call("/api/stop", {}))
    time.sleep(1.5)
    s = show("1.5 s after stop")
    check("stop latches and the rover is still", s["latched"] and abs(s["v"]) < 0.01)
    code, _ = call("/api/helm", {"thrust": 0.3, "steer": 0.0})
    check(f"manual drive refused while latched (got {code})", code == 409)
    print("  resume", call("/api/resume", {}))
    time.sleep(1.0)
    s = show("1 s after resume")
    check("resume drives on to the same target", s["mode"] == "auto" and not s["latched"])
    s = wait_done(12)
    show("end of A")

    print("B. override on, then override off back to the same target")
    print("  target", call("/api/target", {"ahead_m": 0.8}))
    time.sleep(1.0)
    for _ in range(10):                       # 1.5 s of operator input at zero, as the HMI would send it
        call("/api/helm", {"thrust": 0.0, "steer": 0.0})
        time.sleep(0.15)
    s = show("during override")
    check("any drive command takes the helm", s["mode"] == "manual")
    target_before = s["target"]
    print("  override_off", call("/api/override_off", {}))
    time.sleep(1.0)
    s = show("1 s after override off")
    check("back to the autopilot with the same target", s["mode"] == "auto" and s["target"] == target_before)
    s = wait_done(12)
    show("end of B")

    print("C. heartbeat watchdog")
    print("  target", call("/api/target", {"ahead_m": 0.8}))
    t_end = time.time() + 1.5
    while time.time() < t_end:                # heartbeats every 0.3 s while it drives
        call("/api/heartbeat", {})
        time.sleep(0.3)
    t_last = time.time()
    latched_at = None
    while time.time() < t_last + 3.0:
        s = state()
        if s["latched"]:
            latched_at = time.time() - t_last
            break
        time.sleep(0.05)
    s = show("after heartbeats stopped")
    check(f"lost heartbeat latches a stop (after {latched_at and round(latched_at, 2)} s)",
          latched_at is not None and s["latch_reason"] == "heartbeat lost" and latched_at < 1.5)
    time.sleep(1.0)
    s = show("1 s later")
    check("the rover is still", abs(s["v"]) < 0.01)
    print("  resume", call("/api/resume", {}))
    s = wait_done(12)
    show("end of C")


if __name__ == "__main__":
    main()
