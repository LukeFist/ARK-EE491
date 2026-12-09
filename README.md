# ARK-EE491

ARK (Autonomous Retrieval of KRUPS), Team 22, EE491.

This repository holds what runs on the rover's Raspberry Pi 5, the HMI that runs on the operator's laptop, and the tests.

The team's final report (EE491, Fall 2026) is [`reports/ARK_Final_Report_Team22.pdf`](reports/ARK_Final_Report_Team22.pdf).

| Part | Where | What it does |
| --- | --- | --- |
| **CLDP** | `run_cldp.py`, `CLDP/` | Reads GPS and compass from the Pixhawk (M9N plugged in) and AIS traffic. Puts one NMEA 0183 stream on UDP 10110 for navigation and the HMI. |
| **AIS traffic** | `mock/` | Simulated AIS vessels around the rover. A phone can join as one more vessel. Stands in for the transceiver. |
| **Navigation** | `NavPathfinding/arknav/` | The helm: guidance to waypoints, mission phases, COLREGs give-way, obstacle avoidance and the capsule approach. Drives the rover's ESP32. Web page on port 8833. |
| **Vision** | `Vision/rover/` | Camera viewer with the capsule detector (`capsule_v3`, NCNN). Reports capsule distance and bearing to navigation. |
| **HMI** | `ARK_HMI/` | The operator's screen on the laptop: live video, tactical map, telemetry, alerts, mission buttons, Override and Stop. Sends commands to navigation over HTTP on port 8833 and reads the NMEA stream from CLDP. |
| **Deploy** | `deploy/`, `NavPathfinding/arknav/deploy/` | systemd unit for CLDP and the start-up scripts. |

## Layout

```
run_cldp.py                     CLDP entry point
CLDP/
├── runner.py, headless.py      main loop and command line
├── nmea/                       NMEA framing, AIS encode/decode, GNSS sentences, UDP bus, record/replay
├── nav/                        own ship, CPA/TCPA, AIS receiver, own AIS reports, L4 link
├── sensors/                    serial NMEA devices, Pixhawk (MAVLink -> NMEA)
└── tests/                      automated tests (pytest)
mock/                           AIS traffic sim, phone vessel (python3 -m mock)
NavPathfinding/arknav/
├── README.md, API.md           how to install and run it; the HTTP calls the HMI uses
├── arknav/                     helm (python3 -m arknav.helm) and its modules
├── deploy/demo_rover.sh        starts/stops helm, viewer, CLDP and traffic together
├── deploy/restream.py          lighter copy of the camera stream for a weak link
├── deploy/demo_up.sh, linkcheck.sh   laptop side: start the rover and open the HMI; check the link
├── tools/replay_run.py         replays a recorded run
├── tests/                      automated tests (pytest)
└── test_records/               records of the simulated tests of 30 Sep 2026
Vision/rover/
├── README.md                   user guide (written 6 Oct 2026)
├── src/viewer.py               camera, detector, range/bearing, stream
├── calib/                      fisheye intrinsics, range fits (capsule, cone), calibrate_fisheye.py
├── capsule/capsule_v3_640_ncnn_model/
├── capsule/capsule_range/      lens model that viewer.py imports
├── capsule/sim/, capsule/train/   scripts that rendered the training pictures and trained the model
└── requirements.lock
deploy/
├── cldp.service                systemd unit for CLDP at boot
├── rover_up.sh                 CLDP + traffic, for integration runs
└── start_ark.sh                starts, stops or checks everything, with the folders set (copy to ~)
ARK_HMI/                        HMI for the operator's laptop (python main.py)
```

## Getting into the rover

You set the rover up once with a monitor and keyboard. After that you SSH in from a laptop on the same WiFi. The rover's small OLED screen is covered by the parts on top, so it can't be used to read the IP.

**You need:** a monitor, a micro HDMI to HDMI cable (the Pi 5 has micro HDMI ports), a USB keyboard and mouse, and a laptop on the same WiFi.

1. Plug in the monitor, keyboard and mouse, and turn the rover on. The desktop logs in by itself as `ws`. Open a terminal from the top bar.
2. Set a password you know for `ws` (it does not ask for the old one):
   ```sh
   sudo passwd ws
   ```
3. Connect it to WiFi. For eduroam, put your own linkblue login in the saved `eduroam` profile:
   ```sh
   sudo nmcli con modify eduroam 802-1x.identity "<linkblue>@uky.edu" 802-1x.password "<linkblue password>"
   sudo nmcli con up eduroam
   ```
   For any other WiFi: `sudo nmcli dev wifi connect "<network name>" password "<wifi password>"`
4. Find its IP: `hostname -I`. The first number is the IP.
5. From your laptop on the same WiFi: `ssh ws@<IP>`, with the password from step 2.

Notes:

- The IP can change after a reboot or reconnect. If SSH stops working, plug the monitor back in and run `hostname -I` again.
- `ugvrpi.local` does not work on eduroam, so use the IP.
- To stop needing the IP, put the rover on your own Tailscale (already installed): `sudo tailscale up`, open the link it prints, and log in. Then `ssh ws@ugvrpi` works from anywhere on your tailnet.
- If the rover can't find any WiFi it knows, it starts its own hotspot, `AccessPopup`, at `192.168.50.5`.
- `ws` has full sudo. Everything below is already set up under `ws` on this rover.

## Setup (on the Pi)

```sh
# CLDP and traffic
cd ~/ARK-EE491
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
sudo usermod -aG dialout $USER        # serial ports without sudo; log in again

# Navigation: runs from a copy at ~/arknav
cp -r NavPathfinding/arknav ~/arknav

# Vision: runs from /srv/ark/vision
sudo mkdir -p /srv/ark/vision && sudo chown $USER /srv/ark/vision
cp -r Vision/rover/* /srv/ark/vision/
cd /srv/ark/vision && python3 -m venv .venv && .venv/bin/pip install -r requirements.lock
```

`demo_rover.sh` expects CLDP at `/home/luke/ARK-491` by default, so set `CLDP_DIR=~/ARK-EE491`. To use other paths, also set
`ARKNAV` and `VISION_DIR`.

`deploy/start_ark.sh` sets all three for you. Copy it to the home folder: `cp deploy/start_ark.sh ~/`. `NavPathfinding/arknav/rover_calib.json` is this rover's gyro calibration, which the helm reads from `~/arknav`.

## Running

**Everything at once:**

```sh
~/start_ark.sh start                       # also: stop, restart, status
sh ~/arknav/deploy/demo_rover.sh start     # the same, if CLDP_DIR is set
INDOOR=1 sh ~/arknav/deploy/demo_rover.sh  # helm + viewer only, board IMU, no GPS
```

The helm page is at `http://<rover>:8833`.

**Parts on their own:**

| What | Command |
| --- | --- |
| CLDP + traffic | `deploy/rover_up.sh` (`HMI=<laptop>` also sends the stream to the HMI laptop) |
| CLDP alone | `.venv/bin/python run_cldp.py --pixhawk /dev/serial/by-id/usb-Holybro... --host 127.0.0.1 --wait` |
| CLDP at boot | `deploy/cldp.service` (install steps inside the file) |
| Traffic alone | `python3 -m mock --ais-only` (`-h` lists the options) |
| Helm | `cd ~/arknav && python3 -m arknav.helm --link /dev/ttyAMA0` |
| Vision viewer | `cd /srv/ark/vision && .venv/bin/python src/viewer.py --source usb --model capsule/capsule_v3_640_ncnn_model` |
| Watch the NMEA stream | `nc -lu 10110` |

`run_cldp.py -h`, `python3 -m mock -h` and `python3 -m arknav.helm -h` list
every option.

## HMI (on the laptop)

```sh
python3 -m venv .venv
.venv/bin/pip install -r ARK_HMI/requirements.txt
cd ARK_HMI && ../.venv/bin/python main.py
```

`ARK_HELM_URL` and `ARK_VIDEO_URL` set the addresses of the rover's helm and video (the defaults are in `ARK_HMI/comms.py`). The drop point and home for the Mission buttons are read from `ARK_HMI/mission_config.json`; `mission_config.json.example` shows the format.

## Tests

```sh
.venv/bin/pip install pytest matplotlib
.venv/bin/python -m pytest CLDP/tests                             # CLDP, 128 tests
cd NavPathfinding/arknav && ../../.venv/bin/python -m pytest      # navigation, 421 tests
```

## Ports

| Port | What |
| --- | --- |
| UDP 10110 | NMEA stream from CLDP (`!AIVDM`, `!AIVDO`, `$GPRMC`, `$GPGGA`, `$HCHDT`, ...) |
| UDP 10111 | Copy of the stream for the phone panel |
| TCP 5002 | Simulated AIS traffic, read by CLDP |
| 8443 | Phone vessel page (HTTPS, self-signed certificate) |
| 8833 | Helm web page and API |

## Hardware

- **Pixhawk 6C Mini** over USB (`/dev/serial/by-id/usb-Holybro*`), with the Holybro M9N GPS and compass plugged in.
- **Waveshare ESP32 driver board** on `/dev/ttyAMA0`, driven by the helm.
- **USB camera**, read by the vision viewer.
- **AIS:** simulated by `mock/`. The rover has no transceiver.
