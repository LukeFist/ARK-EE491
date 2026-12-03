"""Measure the rover's heading sensor and turn response against the floor.

Run on the rover's Pi, with nothing else reading /dev/ttyAMA0.

    python3 -m arknav.rover_calibrate bias           # 10 s still: gyro bias and stream health
    python3 -m arknav.rover_calibrate spin --dir left   # turn it by hand one full turn: counts per degree
    python3 -m arknav.rover_calibrate heading        # live heading from the gyro, to check against marks
    python3 -m arknav.rover_calibrate steps          # drives: turn in place at several Z, real rate vs sent
    python3 -m arknav.rover_calibrate turn           # drives: ten 90 degree turns in place, steered by the gyro
    python3 -m arknav.rover_calibrate speed          # drives: straight at several X, real speed, rise and coast

The board streams T:1001 with "gz", the raw gyro around the vertical axis in
counts. Its scale is not trusted from a datasheet: `spin` measures it.
Results go to rover_calib.json in the current folder; every run also writes
its raw samples to a CSV.
"""

import argparse
import csv
import json
import math
import threading
import time

from arknav.rover import (FEEDBACK_BASE_INFO, TURN_I_MAX, GyroOdometry, Rover, TurnRateLoop, open_link,
                          turn_in_place_rate)

CALIB_FILE = "rover_calib.json"
DEFAULT_LINK = "/dev/ttyAMA0"


def load_calib():
    try:
        with open(CALIB_FILE) as f:
            return json.load(f)
    except FileNotFoundError:
        return {}


def save_calib(calib):
    with open(CALIB_FILE, "w") as f:
        json.dump(calib, f, indent=2)
    print(f"saved  {CALIB_FILE}")


class Feed:
    """Every T:1001 sample with its arrival time, plus a count of lines that did not parse."""

    def __init__(self, rover):
        self.rover = rover
        self.samples = []      # (t, msg)
        self.bad = 0

    def pump(self):
        for line in self.rover.poll():
            try:
                msg = json.loads(line)
            except ValueError:
                self.bad += 1
                continue
            if isinstance(msg, dict) and msg.get("T") == FEEDBACK_BASE_INFO:
                self.samples.append((time.monotonic(), msg))

    def collect(self, seconds, every=None):
        """Read for this long; call every() about five times a second if given."""
        end = time.monotonic() + seconds
        next_call = 0.0
        while time.monotonic() < end:
            self.pump()
            if every and time.monotonic() >= next_call:
                every()
                next_call = time.monotonic() + 0.2
            time.sleep(0.01)


def integrate(samples, bias):
    """Sum of (gz - bias) * dt over consecutive samples, in counts times seconds."""
    total = 0.0
    for (t0, m0), (t1, _) in zip(samples, samples[1:]):
        total += (m0["gz"] - bias) * (t1 - t0)
    return total


def left_sign(calib):
    """+1 if gz counts up when the rover turns left, so headings come out left positive like Z."""
    return 1 if calib.get("left_is_positive", True) else -1


def write_csv(name, samples):
    with open(name, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "gz", "L", "R", "odl", "odr", "v"])
        t0 = samples[0][0] if samples else 0.0
        for t, m in samples:
            w.writerow([round(t - t0, 3), m.get("gz"), m.get("L"), m.get("R"), m.get("odl"), m.get("odr"), m.get("v")])
    print(f"wrote  {name}")


def stamp():
    return time.strftime("%Y%m%d-%H%M%S")


def cmd_bias(rover, seconds=10.0):
    feed = Feed(rover)
    rover.request_feedback()
    print(f"keep the rover still for {seconds:.0f} s")
    feed.collect(seconds)
    s = feed.samples
    if len(s) < 10:
        print(f"only {len(s)} samples; is something else reading the port?")
        return
    gz = [m["gz"] for _, m in s]
    mean = sum(gz) / len(gz)
    sd = math.sqrt(sum((g - mean) ** 2 for g in gz) / len(gz))
    rate = (len(s) - 1) / (s[-1][0] - s[0][0])
    gaps = [b[0] - a[0] for a, b in zip(s, s[1:])]
    print(f"samples {len(s)} at {rate:.1f} per s, longest gap {max(gaps) * 1000:.0f} ms, unparsed lines {feed.bad}")
    print(f"gz bias {mean:.2f} counts, spread {sd:.2f}")
    print(f"battery {s[-1][1].get('v', 0) / 100:.2f} V")
    if feed.bad:
        print("unparsed lines mean another program is sharing the port; stop it before trusting any number here")
    write_csv(f"bias_{stamp()}.csv", s)
    calib = load_calib()
    calib["gz_bias"] = mean
    calib["stream_hz"] = rate
    save_calib(calib)


def cmd_spin(rover, direction):
    calib = load_calib()
    if "gz_bias" not in calib:
        print("run bias first")
        return
    feed = Feed(rover)
    done = threading.Event()
    rover.request_feedback()
    print(f"line the rover up with a mark, press Enter, turn it {direction} by hand exactly one full turn, press Enter again")
    input()
    feed.samples.clear()
    threading.Thread(target=lambda: (input(), done.set()), daemon=True).start()
    while not done.is_set():
        feed.pump()
        time.sleep(0.01)
    s = feed.samples
    total = integrate(s, calib["gz_bias"])
    per_deg = abs(total) / 360.0
    sign = 1 if total > 0 else -1
    print(f"turned {direction}, gz summed {'positive' if sign > 0 else 'negative'}, {abs(total):.0f} count seconds, {per_deg:.3f} per degree, {len(s)} samples, unparsed {feed.bad}")
    write_csv(f"spin_{direction}_{stamp()}.csv", s)
    calib.setdefault("spins", []).append({"direction": direction, "per_deg": per_deg, "gz_sign": sign})
    spins = calib["spins"]
    calib["gz_per_deg"] = sum(x["per_deg"] for x in spins) / len(spins)
    left_signs = {x["gz_sign"] for x in spins if x["direction"] == "left"}
    right_signs = {x["gz_sign"] for x in spins if x["direction"] == "right"}
    if left_signs and right_signs and (len(left_signs) > 1 or left_signs == right_signs):
        print("the gyro sign does not match the directions given; check which way it was turned")
    elif left_signs or right_signs:
        calib["left_is_positive"] = (left_signs or {-s for s in right_signs}) == {1}
    print(f"all spins: " + ", ".join(f"{x['direction']} {x['per_deg']:.3f}" for x in spins))
    save_calib(calib)


def cmd_heading(rover):
    calib = load_calib()
    if "gz_per_deg" not in calib or "left_is_positive" not in calib:
        print("run bias and spin first")
        return
    feed = Feed(rover)
    rover.request_feedback()
    print("heading from the gyro, left positive, starting at 0. Ctrl C to stop")
    heading = 0.0
    last = None
    try:
        while True:
            feed.pump()
            s = feed.samples
            if len(s) >= 2:
                heading += left_sign(calib) * integrate(s, calib["gz_bias"]) / calib["gz_per_deg"]
                feed.samples = s[-1:]
            if last is None or time.monotonic() - last > 0.25:
                print(f"\r{heading:8.1f} deg   ", end="", flush=True)
                last = time.monotonic()
            time.sleep(0.01)
    except KeyboardInterrupt:
        print()


def cmd_steps(rover, z_values, x, hold, settle):
    calib = load_calib()
    if "gz_per_deg" not in calib or "left_is_positive" not in calib:
        print("run bias and spin first")
        return
    print(f"sent  {rover.setup()}")
    rover.request_feedback()
    feed = Feed(rover)
    results = []
    all_samples = []
    try:
        for z in z_values:
            print(f"X {x}  Z {z:+.2f} for {hold:.1f} s")
            feed.samples = []
            feed.collect(hold, every=lambda: rover.drive(x, z))
            moving = feed.samples
            feed.samples = []
            rover.stop()
            feed.collect(settle, every=rover.stop)
            all_samples += moving + feed.samples
            steady = [m["gz"] for t, m in moving if t >= moving[0][0] + hold / 2] if moving else []
            if not steady:
                print("  no samples")
                continue
            counts = sum(steady) / len(steady) - calib["gz_bias"]
            real = left_sign(calib) * math.radians(counts / calib["gz_per_deg"])
            ratio = real / z if z else float("nan")
            print(f"  real {real:+.3f} rad/s  ({math.degrees(real):+.1f} deg/s)  real/sent {ratio:.2f}")
            results.append({"x": x, "z": z, "real": real, "ratio": ratio})
    finally:
        rover.stop()
    write_csv(f"steps_{stamp()}.csv", all_samples)
    calib.setdefault("steps", []).append({"at": stamp(), "battery": all_samples[-1][1].get("v") if all_samples else None, "results": results})
    save_calib(calib)


def odo_m(msg):
    """Mean of the two wheel odometers, in metres (the board reports centimetres)."""
    return (msg.get("odl", 0) + msg.get("odr", 0)) / 200.0


def speed_series(samples):
    """(t, speed m/s) between consecutive samples, from the wheel odometers."""
    out = []
    for (t0, m0), (t1, m1) in zip(samples, samples[1:]):
        if t1 > t0:
            out.append((t1, (odo_m(m1) - odo_m(m0)) / (t1 - t0)))
    return out


def cmd_speed(rover, x_values, hold, settle):
    """Drive straight at each X and measure the real speed, the rise time and the coast after a stop."""
    calib = load_calib()
    print(f"sent  {rover.setup()}")
    rover.request_feedback()
    feed = Feed(rover)
    results = []
    all_samples = []
    try:
        for x in x_values:
            input(f"X {x:.2f} for {hold:.1f} s, about {x * hold:.1f} m straight ahead. Clear the path, press Enter ")
            feed.samples = []
            feed.collect(hold, every=lambda: rover.drive(x, 0.0))
            moving = feed.samples
            feed.samples = []
            rover.stop()
            feed.collect(settle, every=rover.stop)
            stopping = feed.samples
            all_samples += moving + stopping
            if len(moving) < 4:
                print("  no samples")
                continue
            t_start = moving[0][0]
            fwd = [(m.get("odl", 0) - moving[0][1].get("odl", 0), m.get("odr", 0) - moving[0][1].get("odr", 0)) for _, m in moving]
            dl, dr = fwd[-1]
            speeds = speed_series(moving)
            steady = [v for t, v in speeds if t >= t_start + hold / 2]
            real = sum(steady) / len(steady) if steady else float("nan")
            # Rise: first time the speed reaches 63% of steady, the time constant of a first order lag.
            rise = next((t - t_start for t, v in speeds if v >= 0.63 * real), float("nan"))
            coast = odo_m(stopping[-1][1]) - odo_m(moving[-1][1]) if stopping else float("nan")
            print(f"  encoders moved L {dl:+} R {dr:+} ({'up' if dl > 0 and dr > 0 else 'NOT both up'} driving forward)")
            print(f"  real {real:.3f} m/s  real/sent {real / x:.2f}  63% rise {rise:.2f} s  coast {coast * 100:.1f} cm")
            results.append({"x": x, "real": real, "ratio": real / x, "rise_s": rise, "coast_m": coast,
                            "odl_counts": dl, "odr_counts": dr})
    finally:
        rover.stop()
    if all_samples:
        write_csv(f"speed_{stamp()}.csv", all_samples)
    calib.setdefault("speed", []).append({"at": stamp(), "battery": all_samples[-1][1].get("v") if all_samples else None, "results": results})
    save_calib(calib)


def approach(rover, odo, loop, goal, log):
    """Turn toward goal (radians) under the gyro; stop within 1 degree, then let it settle.
    The per tick rate is rover.turn_in_place_rate, the same recipe the autopilot turns by."""
    last = time.monotonic()
    end = last + 10.0
    loop.command(0.0, 0.0, 0.0, 0.0)          # fresh integral for every approach
    while time.monotonic() < end:
        rover.poll()
        now = time.monotonic()
        r_want = turn_in_place_rate(goal - odo.heading, odo.r)
        if r_want == 0.0:
            break
        z = loop.command(0.0, r_want, odo.r, now - last)
        rover.drive(0.0, z)
        log.append((now, odo.heading, odo.r, r_want, z))
        last = now
        time.sleep(0.05)
    rover.stop()
    settle = time.monotonic() + 1.0
    while time.monotonic() < settle:
        rover.poll()
        rover.stop()
        log.append((time.monotonic(), odo.heading, odo.r, 0.0, 0.0))
        time.sleep(0.05)


def turn_by(rover, odo, loop, degrees, log, tries=3):
    """Turn in place by this many degrees (left positive) using the gyro.
    After each stop it checks the gyro and corrects what is left over.
    Returns the gyro's final reading and how many approaches it took."""
    start = odo.heading
    goal = start + math.radians(degrees)
    for n in range(1, tries + 1):
        approach(rover, odo, loop, goal, log)
        if abs(goal - odo.heading) < math.radians(2.0):
            break
    return math.degrees(odo.heading - start), n


def cmd_turn(rover, odo, count, degrees):
    print(f"sent  {rover.setup()}")
    rover.request_feedback()
    loop = TurnRateLoop(i_max=TURN_I_MAX)
    log = []
    print(f"{count} turns of {degrees:.0f} degrees, alternating left and right; Ctrl C stops it")
    print("mark the rover's front with tape before each turn and check where it stops")
    results = []
    try:
        for i in range(count):
            want = degrees if i % 2 == 0 else -degrees
            input(f"turn {i + 1}: {'left' if want > 0 else 'right'} {degrees:.0f}. Press Enter to go ")
            got, tries = turn_by(rover, odo, loop, want, log)
            results.append(got)
            print(f"  gyro says {got:+.1f} degrees after {tries} {'approach' if tries == 1 else 'approaches'}")
    finally:
        rover.stop()
        name = f"turn_{stamp()}.csv"
        with open(name, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t", "heading_deg", "rate", "rate_want", "z"])
            for t, h, r, rw, z in log:
                w.writerow([round(t, 3), round(math.degrees(h), 2), round(r, 3), round(rw, 3), round(z, 3)])
        print(f"wrote  {name}")
    if results:
        errs = [abs(abs(g) - degrees) for g in results]
        print(f"gyro error: worst {max(errs):.1f}, mean {sum(errs) / len(errs):.1f} degrees; now compare each with the tape")


def main():
    ap = argparse.ArgumentParser(description="Measure the rover's gyro and turn response.")
    ap.add_argument("what", choices=["bias", "spin", "heading", "steps", "turn", "speed"])
    ap.add_argument("--link", default=DEFAULT_LINK)
    ap.add_argument("--dir", choices=["left", "right"], default="left", help="which way spin will be turned by hand")
    ap.add_argument("--z", default="0.5,-0.5,1.0,-1.0,2.0,-2.0,3.0,-3.0", help="turn rates to try, rad/s")
    ap.add_argument("--x", type=float, default=0.0, help="forward speed during steps, m/s")
    ap.add_argument("--xs", default="0.2,0.4,0.6", help="forward speeds for the speed test, m/s")
    ap.add_argument("--hold", type=float, default=3.0, help="seconds at each turn rate")
    ap.add_argument("--settle", type=float, default=1.5, help="seconds stopped between turn rates")
    ap.add_argument("--count", type=int, default=10, help="turns for the turn test")
    ap.add_argument("--degrees", type=float, default=90.0, help="size of each turn in the turn test")
    args = ap.parse_args()

    odo = None
    if args.what == "turn":
        calib = load_calib()
        if "left_is_positive" not in calib:
            print("run bias and spin first")
            return
        odo = GyroOdometry(calib)
    rover = Rover(open_link(args.link), odometry=odo)
    try:
        if args.what == "bias":
            cmd_bias(rover)
        elif args.what == "spin":
            cmd_spin(rover, args.dir)
        elif args.what == "heading":
            cmd_heading(rover)
        elif args.what == "turn":
            cmd_turn(rover, odo, args.count, args.degrees)
        elif args.what == "speed":
            cmd_speed(rover, [float(x) for x in args.xs.split(",")], args.hold, args.settle)
        else:
            cmd_steps(rover, [float(z) for z in args.z.split(",")], args.x, args.hold, args.settle)
    finally:
        rover.link.close()


if __name__ == "__main__":
    main()
