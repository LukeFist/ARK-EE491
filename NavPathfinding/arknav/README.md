# arknav

ARK Navigation and Pathfinding. From a fix (position and heading) and a route of waypoints, Navigation produces a `NavCommand` every tick: the waypoint, the heading to hold in degrees true, and a speed request (`stop`, `slow` or `cruise`). It also judges progress (heading reached, closing on the waypoint, cross track error) for the HMI.

How the vessel follows that command is the vessel side's job: the partner team on the boat. In this project two stand ins play that role, a simulated boat on the `physics.py` hull and the Waveshare rover.

## Setup

Needs Python 3.11 or newer.

```sh
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

## Run the sim

```sh
python -m arknav.sim
```

Runs a scripted command sequence and writes `plots/track.png` (XY track) and `plots/speed.png` (speed against time). `--dt` sets the physics step, `--out` the output folder.

## Manual helm

```sh
python -m arknav.helm
```

Opens on http://127.0.0.1:8833, a rover test page. Throttle and rudder drive the vessel stand in directly (manual control on the real boat belongs to the partner team), and each tick sends the result to the rover as `{"T":13,"X":m/s,"Z":rad/s}`. With no `--link` it is a dry run on the simulated boat: nothing is sent, the page shows what would be. If the page stops sending for 1 s, manual input lapses. Stop halts at once and latches until Resume.

### Autopilot

Set a target by lat/lon, by a range and a bearing from the bow, or by clicking the map. `guidance.py` steers along the leg from where the target was set (line of sight, 1 m lookahead on the rover), asks for `slow` inside 0.6 m and `stop` once the waypoint is reached (inside 0.10 m) or passed (the line square to the leg crossed within 0.40 m). The page shows the command, the progress and the latest alerts.

With `--gyro rover_calib.json` the vessel is the rover stand in (`RoverVessel`): past 20 deg off the commanded heading it turns in place by the gyro, then drives at 0.12 m/s (`slow`) or 0.30 m/s (`cruise`) and trims the heading as it goes. Without `--gyro` the vessel is the simulated boat (`SimVessel`). `--arrive M` sets the accept radius; `--log` writes every tick to a CSV (on with `--gyro`).

The gyro only measures turns, so the true heading the vessel points at the start comes from outside, a phone compass for now: `--heading DEG` at startup, or the heading field on the page, which Reset applies.

### GPS and compass from CLDP (L4)

```sh
python -m arknav.helm --link /dev/ttyAMA0 --gyro rover_calib.json --l4          # log GPS beside odometry
python -m arknav.helm --link /dev/ttyAMA0 --gyro rover_calib.json --l4 --gps    # steer by GPS
python -m arknav.helm --l4 fake --gps                                            # the same on the Mac, made up GPS
python -m arknav.helm --link /dev/ttyAMA0 --gyro rover_calib.json --imu pixhawk --l4   # heading and turn rate from the Pixhawk, no bias step
```

`--l4` reads Luke's `L4Link(port=10110).snapshot()` every tick (`gnss.py`). `--cldp DIR` points at the CLDP folder holding `nav/link.py` if it is not in one of the usual places; `--l4-port` changes 10110. The first fix becomes the map origin and Reset moves it to the current fix, so the log (on by default with `--l4`) holds odometry (`base_x`, `base_y`, `base_heading`) and GPS (`gps_x`, `gps_y`, `compass`, accuracy and ages) from the same start.

`--gps` makes Navigation steer by the fix and the compass, with the `ROVER_GPS` presets (arrive inside 3 m; stop when the fix or compass is 2.5 s old). The compass comes about twice a second, so between readings the heading is carried by the gyro's turn. Until the first fix no target is taken. `--l4 fake` stands in for CLDP on the Mac with a made up GPS (1.5 m wandering error, 1 Hz) and compass (2 deg, 2 Hz) over the sim; `POST /api/fake_l4 {"gps": false}` unplugs it. The page's gps row shows fix, accuracy, ages and FAKE.

### Mission and AIS traffic

```sh
python -m arknav.helm --l4 fake --gps                  # on the Mac: Mission box on the page, made up AIS buttons
python -m arknav.helm --link /dev/ttyAMA0 --gyro rover_calib.json --imu pixhawk --l4 --gps --vision --api-only   # the rover
```

`POST /api/mission` runs a recovery in order (`mission.py`): transit to the drop point, orbit it, search an expanding square once the capsule is down, approach a capsule track, hand off at the standoff, return home once it is aboard. The operator only says start, dropped, aboard or cancel. Every autopilot heading also goes past the AIS traffic from L4 (`colregs.py`): give way with a turn to starboard (or a stop), or stand on, by the COLREGs. Under `--l4 fake`, `POST /api/fake_l4 {"encounter": "crossing_starboard"}` (or `crossing_port`, `head_on`, `overtaking`, `stationary`) sends a made up vessel on a collision course; `{"clear_vessels": true}` removes them. Calls and phases in API.md.

### L10 relay to CLDP

```sh
python -m arknav.helm --link /dev/ttyAMA0 --gyro rover_calib.json --relay
```

`--relay` listens on TCP 10111 (all interfaces; `--relay PORT` for another). Every NMEA line read off the board (`$`, `!`) goes to every connected client unchanged, ending in `\r\n`, and ten times a second the helm adds `$HCHDT,<deg>,T` with its heading in degrees true. No `$HCHDT` goes out while the measured heading is more than 0.5 s old. CLDP connects with `python3 run_cldp.py --nmea socket://<helm host>:10111` and reconnects every 2 s, so either side can start first. To watch it by hand: `nc <helm host> 10111`. `/api/state` shows `relay` (port, clients, lines sent, headings sent).

### Connecting the rover

Three routes; the board firmware (Waveshare `ugv_base_ros`) takes the same JSON on all of them.

| Route | How | `--link` |
|---|---|---|
| USB cable, Mac to the ESP32 board | `python -m arknav.helm --list` to find the port | `/dev/cu.usbserial-...` (or whatever `--list` shows) |
| The board's own Wi-Fi | Join SSID `UGV` with the firmware's default password | `http://192.168.4.1` |
| Through the rover's Pi | Waveshare's `app.py` holds the serial port and must be off; run the helm on the Pi | `/dev/ttyAMA0`, plus `--host <Pi address>` to open the page from the Mac |

Check a link before driving. This sends the chassis type and asks for one feedback line; no drive command:

```sh
python -m arknav.helm --link <url> --check
```

`T:1001 L=... R=... battery=... V` means the board is answering. Then run the helm with the same `--link`, wheels off the ground first.

## Run the tests

```sh
pytest
```

## Layout

```
Navigation
arknav/guidance.py   NavCommand, Route, Leg, Guidance: fix and route in, heading and speed request out
arknav/progress.py   ProgressMonitor: heading reached, closing, off track, stall, stale fix, alerts
arknav/helm.py       mode and authority (stop latch, heartbeat, manual, auto), loop, HTTP API; helm.html is the test page
arknav/relay.py      L10: NMEA off the board plus $HCHDT to CLDP over TCP 10111
arknav/gnss.py       L4: GPS fix, compass and AIS targets from CLDP (L4Source), FakeL4 for the Mac
arknav/mission.py    mission phases: transit, orbit, search, approach, handoff, return
arknav/colregs.py    AIS traffic: CPA, COLREGs roles, give way or stand on
arknav/approach.py   capsule approach by the camera bearing, standoff, handoff
arknav/vision.py     L1: Vision detections placed on the map, capsule track

Vessel side (stand ins for the partner team)
arknav/vessel.py     SimVessel: a simulated helmsman on the physics.py hull
arknav/physics.py    the simulated hull: VesselState, CommandPacket, VesselParams, step()
arknav/rover.py      rover driver (T:13 over dry, serial, socket or HTTP), GyroOdometry, TurnRateLoop, RoverVessel

Shared and tools
arknav/frames.py     local metres to compass degrees true and lat/lon
arknav/rover_calibrate.py  gyro, turn and speed measurements on the rover
arknav/sim.py        scripted hull run and plots
tests/               unit and closed loop tests
```
