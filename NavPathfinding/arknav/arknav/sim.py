"""Run a scripted command sequence through the physics and plot the result.

    python -m arknav.sim            # writes plots/track.png and plots/speed.png
    python -m arknav.sim --dt 0.05
"""

import argparse
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

from arknav.physics import CommandPacket, VesselParams, VesselState, step  # noqa: E402

# (duration in seconds, thrust, steer)
SCRIPT = [
    (10.0, 1.0, 0.0),   # accelerate straight
    (8.0, 1.0, 1.0),    # hard left
    (6.0, 1.0, 0.0),    # straight
    (8.0, 0.6, -0.5),   # gentle right at part throttle
    (15.0, 0.0, 0.0),   # coast down
]

LINE_COLOR = "#2a78d6"
INK = "#52514e"
GRID = "#e4e3df"


def run(script=SCRIPT, dt=0.1, params=None):
    """Return lists of times and states, starting at rest at the origin."""
    params = params or VesselParams()
    state = VesselState()
    times, states = [0.0], [state]
    t, seq = 0.0, 0
    for duration, thrust, steer in script:
        for _ in range(round(duration / dt)):
            cmd = CommandPacket(seq=seq, t=t, thrust=thrust, steer=steer)
            state = step(state, cmd, dt, params)
            seq += 1
            t = seq * dt
            times.append(t)
            states.append(state)
    return times, states


def _style(ax, title, xlabel, ylabel):
    ax.set_title(title, loc="left", color="#0b0b0b", fontsize=12)
    ax.set_xlabel(xlabel, color=INK)
    ax.set_ylabel(ylabel, color=INK)
    ax.tick_params(colors=INK)
    ax.grid(True, color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color(GRID)


def save_plots(times, states, out_dir):
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    fig, ax = plt.subplots(figsize=(6, 6))
    ax.plot([s.x for s in states], [s.y for s in states], color=LINE_COLOR, linewidth=2)
    ax.plot(states[0].x, states[0].y, "o", color=LINE_COLOR, markersize=8)
    ax.annotate("start", (states[0].x, states[0].y), textcoords="offset points",
                xytext=(8, -12), color=INK)
    ax.set_aspect("equal", adjustable="datalim")
    _style(ax, "Track", "east (m)", "north (m)")
    fig.tight_layout()
    fig.savefig(out_dir / "track.png", dpi=150)
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(8, 4))
    ax.plot(times, [s.v for s in states], color=LINE_COLOR, linewidth=2)
    ax.set_ylim(bottom=0)
    _style(ax, "Speed", "time (s)", "v (m/s)")
    fig.tight_layout()
    fig.savefig(out_dir / "speed.png", dpi=150)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description="Run the scripted vessel sim and save plots.")
    parser.add_argument("--dt", type=float, default=0.1, help="physics step in seconds")
    parser.add_argument("--out", default="plots", help="folder for the PNGs")
    args = parser.parse_args()

    times, states = run(dt=args.dt)
    save_plots(times, states, args.out)
    end = states[-1]
    print(f"{times[-1]:.1f} s simulated, end {end.x:.2f} m east, {end.y:.2f} m north, v={end.v:.3f} m/s")
    print(f"plots written to {args.out}/track.png and {args.out}/speed.png")


if __name__ == "__main__":
    main()
