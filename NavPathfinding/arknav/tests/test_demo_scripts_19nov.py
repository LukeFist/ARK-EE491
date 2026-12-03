"""19 Nov 2026: the launcher scripts' new settings, run on the Mac with stand ins for the rover.

The ssh to the rover is a stand in that runs the remote command in a temporary home folder, so
rsync, du and the helm's --help check run for real without a rover.
"""

import json
import os
import signal
import socket
import subprocess
import sys
import time
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

FAKE_SSH = """#!/bin/sh
while [ $# -gt 0 ]; do
    case "$1" in
        -o) shift 2 ;;
        -*) shift ;;
        *) break ;;
    esac
done
shift
cd "$FAKE_HOME" && HOME="$FAKE_HOME" exec sh -c "$*"
"""


def free_port(kind=socket.SOCK_STREAM):
    s = socket.socket(socket.AF_INET, kind)
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    return port


def fake_rover(tmp_path):
    home = tmp_path / "rover_home"
    run = home / "demo_run"
    run.mkdir(parents=True)
    for name, text in [("helm_20261119-120000.csv", "t\n1\n"), ("vision_20261119-120000.csv", "t\n"),
                       ("run_20261119-120000.jsonl", '{"kind":"header"}\n'), ("helm.log", "x\n"),
                       ("settings", "heartbeat=off\n"), ("mode", "outdoor\n"), ("restream.settings", "w=480\n"),
                       ("helm.pid", "123\n"), ("camera_20261119-120000.mjpeg", "\xff" * 1000),
                       ("camera_20261119-120000.idx", "1.0 0 1000\n")]:
        (run / name).write_text(text)
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    (bin_dir / "ssh").write_text(FAKE_SSH)
    (bin_dir / "ssh").chmod(0o755)
    env = dict(os.environ, FAKE_HOME=str(home), PATH=f"{bin_dir}:{os.environ['PATH']}", ARKNAV=str(tmp_path / "arknav"),
               ROVER_SSH="rover")
    return env


def today_dir(tmp_path):
    return tmp_path / "arknav" / "field_logs" / time.strftime("%Y-%m-%d") / "rover"


def test_pull_brings_the_run_files_and_not_the_camera(tmp_path):
    env = fake_rover(tmp_path)
    out = subprocess.run(["sh", str(ROOT / "deploy/demo_up.sh"), "pull"], env=env, capture_output=True, text=True,
                         timeout=60)
    assert out.returncode == 0, out.stdout + out.stderr
    got = sorted(p.name for p in today_dir(tmp_path).iterdir())
    assert got == ["helm.log", "helm_20261119-120000.csv", "mode", "restream.settings", "run_20261119-120000.jsonl",
                   "settings", "vision_20261119-120000.csv"]
    assert "demo: pull: 7 files" in out.stdout


def test_pull_camera_prints_the_size_first_and_brings_the_camera(tmp_path):
    env = fake_rover(tmp_path)
    out = subprocess.run(["sh", str(ROOT / "deploy/demo_up.sh"), "pull", "camera"], env=env, capture_output=True,
                         text=True, timeout=60)
    assert out.returncode == 0, out.stdout + out.stderr
    assert "camera files on the rover:" in out.stdout.splitlines()[0]
    got = {p.name for p in today_dir(tmp_path).iterdir()}
    assert "camera_20261119-120000.mjpeg" in got and "camera_20261119-120000.idx" in got and "helm.pid" not in got


def test_stop_says_so_when_the_pull_fails_and_still_stops(tmp_path):
    env = fake_rover(tmp_path)
    (tmp_path / "rover_home" / "arknav" / "deploy").mkdir(parents=True)
    (tmp_path / "rover_home" / "arknav" / "deploy" / "demo_rover.sh").write_text('echo "rover side: $1"\n')
    env["FAKE_HOME"] = str(tmp_path / "rover_home")
    (tmp_path / "arknav").mkdir()
    (tmp_path / "arknav" / "field_logs").write_text("a file where the folder should be")
    out = subprocess.run(["sh", str(ROOT / "deploy/demo_up.sh"), "stop"], env=env, capture_output=True, text=True,
                         timeout=60)
    assert "pull failed; stopping the rover side anyway" in out.stdout
    assert "rover side: stop" in out.stdout


def rover_functions(tmp_path, tail):
    """demo_rover.sh with its command dispatch replaced by tail, in a temporary home."""
    s = (ROOT / "deploy/demo_rover.sh").read_text()
    script = tmp_path / "dr.sh"
    script.write_text(s[:s.rindex('case "${1:-}" in')] + tail)
    return script


def test_rover_script_passes_heartbeat_off_and_vision_silent_only_to_a_helm_that_has_them(tmp_path):
    script = rover_functions(tmp_path, 'helm_extra; echo "EXTRA=$EXTRA"\n')
    env = dict(os.environ, HOME=str(tmp_path), ARKNAV=str(ROOT), HEARTBEAT_S="off")
    out = subprocess.run(["sh", str(script)], env=env, capture_output=True, text=True, timeout=60).stdout
    assert "--heartbeat-s off" in out and "--vision-silent-s 3.0" in out
    # A helm from before today: --heartbeat-s takes seconds only, and there is no --vision-silent-s.
    old = tmp_path / "old"
    (old / "arknav").mkdir(parents=True)
    (old / "arknav" / "__init__.py").write_text("")
    (old / "arknav" / "helm.py").write_text('print("  --heartbeat-s SECONDS  --dodge X  --capsule-memory X")\n')
    env["ARKNAV"] = str(old)
    out = subprocess.run(["sh", str(script)], env=env, capture_output=True, text=True, timeout=60).stdout
    assert "cannot switch the heartbeat limit off" in out and "--heartbeat-s" not in out.split("EXTRA=")[1]
    assert "no --vision-silent-s" in out and "--vision-silent-s" not in out.split("EXTRA=")[1]


def test_rover_summary_reads_plainly_with_no_heartbeat_limit(tmp_path):
    port, vport = free_port(), free_port(socket.SOCK_DGRAM)
    env = dict(os.environ, PYTHONPATH=str(ROOT))
    proc = subprocess.Popen([sys.executable, "-u", "-m", "arknav.helm", "--link", "dry", "--api-only",
                             "--port", str(port), "--vision", str(vport), "--log", "--heartbeat-s", "off",
                             "--vision-silent-s", "3.0"], cwd=tmp_path, env=env, stdout=subprocess.DEVNULL,
                            stderr=subprocess.DEVNULL)
    try:
        for _ in range(50):
            try:
                urllib.request.urlopen(f"http://127.0.0.1:{port}/api/state", timeout=1).read()
                break
            except OSError:
                time.sleep(0.1)
        script = rover_functions(tmp_path, f"HELM=http://127.0.0.1:{port}; summary\n")
        out = subprocess.run(["sh", str(script)], env=dict(os.environ, HOME=str(tmp_path)), capture_output=True,
                             text=True, timeout=60).stdout
    finally:
        proc.send_signal(signal.SIGINT)
        proc.wait(timeout=10)
    assert "demo: no heartbeat limit: a lost link does not stop the rover" in out
    assert "demo: Vision silent for 3.0 s stops the capsule approach" in out
    assert "demo: run recording run_" in out


def test_linkcheck_takes_heartbeat_off(tmp_path):
    """HEARTBEAT_S=off used to be float("off"): the link check would crash before the HMI opened."""
    port = free_port()
    env = dict(os.environ, PYTHONPATH=str(ROOT))
    proc = subprocess.Popen([sys.executable, "-u", "-m", "arknav.helm", "--link", "dry", "--api-only",
                             "--port", str(port), "--heartbeat-s", "off"], cwd=tmp_path, env=env,
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        for _ in range(50):
            try:
                urllib.request.urlopen(f"http://127.0.0.1:{port}/api/state", timeout=1).read()
                break
            except OSError:
                time.sleep(0.1)
        out = subprocess.run(["sh", str(ROOT / "deploy/linkcheck.sh"), "1"], capture_output=True, text=True,
                             timeout=30, env=dict(os.environ, ROVER_HOST="127.0.0.1", HELM_PORT=str(port),
                                                  HEARTBEAT_S="off", VIDEO_PORT=str(free_port())))
    finally:
        proc.send_signal(signal.SIGINT)
        proc.wait(timeout=10)
    assert out.returncode == 0, out.stderr
    assert "Traceback" not in out.stderr and "failed" in out.stdout
