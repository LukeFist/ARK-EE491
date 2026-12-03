# ARK-EE491

ARK (Autonomous Retrieval of KRUPS), Team 22, EE491.

This repository holds only what runs on the rover's Raspberry Pi 5.

| Part | Where | What it does |
| --- | --- | --- |
| **CLDP** | `run_cldp.py`, `CLDP/` | Reads GPS and compass from the Pixhawk (M9N plugged in) and AIS traffic. Puts one NMEA 0183 stream on UDP 10110 for navigation and the HMI. |
| **AIS traffic** | `mock/` | Simulated AIS vessels around the rover. A phone can join as one more vessel. Stands in for the transceiver. |
| **Navigation** | `NavPathfinding/arknav/` | The helm: guidance to waypoints, mission phases, COLREGs give-way, obstacle avoidance and the capsule approach. Drives the rover's ESP32. Web page on port 8833. |
| **Vision** | `Vision/rover/` | Camera viewer with the capsule detector (`capsule_v3`, NCNN). Reports capsule distance and bearing to navigation. |
| **Deploy** | `deploy/`, `NavPathfinding/arknav/deploy/` | systemd unit for CLDP and the start-up scripts. |

## Layout

```
run_cldp.py                     CLDP entry point
CLDP/
├── runner.py, headless.py      main loop and command line
├── nmea/                       NMEA framing, AIS encode/decode, GNSS sentences, UDP bus, record/replay
├── nav/                        own ship, CPA/TCPA, AIS receiver, own AIS reports, L4 link
└── sensors/                    serial NMEA devices, Pixhawk (MAVLink -> NMEA)
mock/                           AIS traffic sim, phone vessel (python3 -m mock)
NavPathfinding/arknav/
├── arknav/                     helm (python3 -m arknav.helm) and its modules
└── deploy/demo_rover.sh        starts/stops helm, viewer, CLDP and traffic together
Vision/rover/
├── src/viewer.py               camera, detector, range/bearing, stream
├── calib/                      fisheye intrinsics, range fits (capsule, cone)
├── capsule/capsule_v3_640_ncnn_model/
└── requirements.lock
deploy/
├── cldp.service                systemd unit for CLDP at boot
└── rover_up.sh                 CLDP + traffic, for integration runs
```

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

## Running

**Everything at once:**

```sh
sh ~/arknav/deploy/demo_rover.sh start     # also: stop, restart, status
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
