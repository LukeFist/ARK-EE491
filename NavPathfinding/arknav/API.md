# Navigation HTTP API (L7, interim)

The helm on the rover's Pi serves this API. The HMI reaches it over Tailscale:

    http://rover:8833

For operator runs the helm is started with `--api-only`, so the dev page is not served and cannot drive the rover by accident:

    python3 -m arknav.helm --link /dev/ttyAMA0 --host 100.89.135.93 --gyro rover_calib.json --api-only

Every call is JSON over HTTP. The helm speaks HTTP/1.1 with keep alive (18 Nov 2026): a client may send many requests on one connection (heartbeats especially); an idle connection is closed after 60 s. HTTP/1.0 clients work as before. Every POST takes a JSON body (`{}` when there is nothing to send) and answers `{"ok": true, ...}` on success or `{"error": "..."}` with the status code below on failure. Positions are latitude and longitude in decimal degrees, headings in degrees true (red lines 1 and 2).

## What Navigation outputs (team decision, 20 Oct 2026)

Navigation hands the vessel side a waypoint, a heading to hold and a speed request. It never sends thrust, rudder or speeds in m/s. The same message appears as `command` in `/api/state`:

| Field | Meaning |
|---|---|
| `seq` | increments every tick |
| `timestamp_utc` | when Navigation produced it, ISO 8601 UTC |
| `mode` | `"AUTO"`, `"MANUAL"` or `"STOPPED"` |
| `speed_request` | `"stop"` (make no way), `"slow"` (lowest speed that still steers), `"cruise"` (normal transit); null in MANUAL |
| `heading_cmd_deg_true` | heading to hold, degrees true; null when nothing is asked |
| `heading_error_deg` | commanded minus measured heading, starboard positive, -180 to 180; null when unknown |
| `waypoint` | `{"lat", "lon"}` the heading leads to, or null |
| `waypoint_index`, `waypoint_count` | position in the route |
| `drive` | MANUAL on the rover only: `{"thrust", "steer"}` from `/api/helm`, null otherwise. On the boat, manual control is the partner team's |

A waypoint is done when the vessel is inside the accept radius, or crosses the line square to the leg at the waypoint within the pass radius. Crossing that line farther out builds a new leg from where the vessel is. The next waypoint's leg always starts from where the vessel is.

## Priority

Operator stop first, then manual control, then the autopilot. A stop latches: nothing moves the rover again until `resume`.

Inside the autopilot, AIS traffic (L4) has its say on every heading request: give way (a turn to starboard, or stop) or stand on, by the COLREGs. Then obstacles Vision sees have the last say (`obstacles.py`, with `--vision`). The `command` then carries the changed heading or `stop`, and `ais` or `obstacles` says why.

How the vessel goes round an obstacle is picked when the helm starts, with `--dodge`:
* `smooth` (default, 18 Nov 2026): when a confirmed obstacle up to 6 m ahead blocks the line, the helm picks a side once and plans a path: a pass point abeam of the obstacle 0.75 m (2.5 ft) from its centre (two for a cluster), then back to the route. The heading follows that path, so it changes smoothly and only at the pass points, and the speed request stays what the route asked for (`cruise` in transit). It replans (same side when it still works) only when the obstacle's estimate moves more than 0.2 m, a new obstacle sits in the path, or the obstacle is gone. `slow` only when a leg turns more than 30 deg off the route (an obstacle found late and close); `stop` only when neither side clears within 3 m of the route. `obstacles.path` is the plan.
* With AIS traffic and an obstacle at once, the obstacle has the last say: the plan is checked against the heading the AIS rules asked for, so a give way turn toward a cone goes round the cone; while giving way the plan runs along the give way heading, and back to the waypoint once the give way ends.
* `legacy`: the 17 Nov behaviour: the smallest turn in 10 deg steps that clears, worked out every tick, at `slow`, with the 17 Nov rover drive numbers and `slow` before every waypoint.

## Calls

### POST /api/heartbeat
Body `{}`. Answers `{"ok": true}`.

The first heartbeat arms a watchdog. From then on, if no heartbeat arrives for 1.0 s (set with the helm's `--heartbeat-s SECONDS`; `heartbeat.timeout_s` in `/api/state` says what is in force), the helm latches a stop with reason `"heartbeat lost"`. Send one every 0.2 to 0.5 s while the HMI is connected. With `--heartbeat-s off` (19 Nov 2026; launcher `HEARTBEAT_S=off`) there is no limit: a lost heartbeat never latches a stop, `heartbeat.limit` is `"off"`, and `heartbeat.timeout_s` reads 86400 (a finite number, because an HMI may divide it). A stop (from any cause) or a reset disarms the watchdog; the next heartbeat arms it again. Until the first heartbeat there is no watchdog.

### POST /api/stop
Body `{}`. Answers `{"ok": true}`.

The rover halts at once and stays halted (latched, reason `"stop"`). The current target is kept so `resume` can continue to it. While latched:
* `/api/helm` answers 409.
* `/api/override_off` answers 409.
* `/api/target` is accepted and stored, but the rover does not move until `resume`.

### POST /api/resume
Body `{}`. Answers `{"ok": true, "mode": "auto" | "manual"}`.

Clears the latch. With a target stored, the autopilot carries on along the same leg. With no target, the helm is in manual at zero throttle and zero rudder. Calling it when not latched does the same.

### POST /api/target
Body, one of:
* `{"lat": 38.0386, "lon": -84.5039}`
* `{"range_m": 2.0, "bearing_rel_deg": 90}`: from where the vessel is, at a bearing from the bow (starboard positive). `{"ahead_m": 2.0}` is the same with bearing 0.
* `{"east_m": 1.0, "north_m": 2.0}`: metres from the helm's origin (test page only).

Answers `{"ok": true, "target": [lat, lon], "latched": false}`; 400 if the body is missing or invalid.

Replaces the route with this one waypoint, on a leg from where the vessel is, and hands the helm to the autopilot. While latched the target is stored and `"latched": true` comes back; the rover stays still until `resume`.

### POST /api/route
Body `{"waypoints": [{"lat": ..., "lon": ...}, ...]}`. Answers `{"ok": true, "waypoint_count": n, "latched": false}`; 400 if a waypoint is missing or invalid.

Replaces the route. The first leg starts from where the vessel is; each later leg starts from where the vessel was when it finished the waypoint before. After the last waypoint the speed request is `stop` until a new target or route arrives.

### POST /api/xte_alert
Body `{"metres": 50}`. Answers `{"ok": true, "xte_alert_m": 50}`.

Sets the ER13 threshold: an `off_track` alert is raised while the cross track error is past it.

### POST /api/helm (override on)
Body `{"thrust": -1.0 to 1.0, "steer": -1.0 to 1.0}` (thrust negative is astern, steer positive turns left). Answers `{"ok": true}`; 400 on bad values; 409 while latched.

Manual control. Any call takes the helm from the autopilot; the target is kept. Send it continuously (every 0.1 to 0.2 s) while the operator is driving: if none arrives for 1.0 s, throttle and rudder go to zero and the boat coasts.

### POST /api/override_off
Body `{}`. Answers `{"ok": true, "mode": "auto"}`; 409 while latched or when there is no target to return to.

Ends manual control and hands the helm back to the autopilot with the target it had, on a new leg from where the operator left the vessel.

### POST /api/approach
Body `{}` or `{"standoff_m": metres}` (0 or more; kept for later approaches when given). Answers `{"ok": true, "state": "approach" | "handoff"}`; 409 with the reason when latched, when Vision is not alive, or when there is neither a capsule track nor a fresh memory of one (`capsule_memory.fresh`). Needs the helm started with `--vision`.

Starts the capsule approach: the autopilot steers by the bearing Vision sees the capsule at, slows near the standoff, stops there facing the capsule (`handoff`), and approaches again if the capsule moves away. `/api/helm` or `/api/stop` ends it. Silent Vision during the approach is a latched stop (`latch_reason` `"vision silent"`).

Out of sight (18 Nov 2026): Vision drops its track 5 s after the last sighting, but the helm remembers where the capsule was last seen for 90 s (`capsule_memory`). While that memory is fresh, the approach carries on: the vessel heads for the remembered spot at `cruise` (going round any obstacle on the way), and within 5 m (16 ft) of it stops, faces it and looks for 6 s. Seeing the capsule again carries the approach on. While approaching or looking, an obstacle on the narrow line to the capsule (from half its range to just past it) is taken to be the capsule seen as an obstacle and is not gone round; obstacles anywhere else still are (helm `--capsule-corridor off`, launcher `CAPSULE_CORRIDOR=off`, turns this off). A stop, a lost heartbeat or manual control during the approach or at the capsule pauses it; `resume` or `override_off` carries on toward the capsule (alert `mission`, "back on the autopilot: carrying on to the capsule"), not into a search. The helm's `--capsule-memory off` (launcher `CAPSULE_MEMORY=off`) turns the memory off: a track lost for 5 s is lost, as before 18 Nov. Only when the look finds nothing, or the memory is older than 90 s, is the capsule lost: in a mission that starts the small search around the remembered spot; on its own it is a latched stop (`"capsule lost"`). `approach.out_of_sight` is `null`, `"recall"` (heading for the spot) or `"look"`. In `handoff`, out of sight, the vessel holds still facing the remembered spot. Alerts: `capsule_recall` ("capsule out of sight: heading for where it was last seen"), `capsule_look` ("at the capsule's last position: looking for it"), `capsule_in_sight` ("capsule in sight again: approaching"), `capsule_lost` ("capsule not found where it was last seen", or "capsule out of sight too long: lost"). On the floor (odometry presets) the look is from 1.5 m for 5 s.

### POST /api/mission
Body, one of:
* `{"event": "start", "drop": {"lat": ..., "lon": ...}}`, optionally with `"home": {"lat", "lon"}` (default: where the vessel is now) and `"transit": [{"lat", "lon"}, ...]` (waypoints before the drop point)
* `{"event": "dropped"}`: the capsule is down. Optionally `"lat"` and `"lon"` (a KRUPS fix, say) to search around instead of the drop point
* `{"event": "aboard"}`: the capsule is aboard; go home
* `{"event": "cancel"}`

Answers `{"ok": true, "phase": ...}`; 400 on a bad body; 409 with the reason when there is no position, no mission running, or the event does not fit the phase (`dropped` after the capsule was found).

Runs the recovery in order, moving on by itself except at the three operator steps:

| Phase | What Navigation does | Moves on when |
|---|---|---|
| `transit` | Route to the drop point. A capsule seen here is logged (`capsule_seen`) and not chased | The drop point is reached: `orbit`, or `approach` when a capsule seen in transit is still remembered (it looks there first; nothing there: `orbit`) |
| `orbit` | Circles the drop point clockwise | `dropped`: `search`. A capsule track: `approach` |
| `search` | Expanding square round where the capsule came down, repeated if nothing is found (`search_done`) | A capsule track: `approach` |
| `approach` | The capsule approach (as `/api/approach`), including going back to look where it was last seen | At the standoff: `handoff`. Not found where it was last seen: `search` round that spot, no latch. Vision silent: latched stop (`vision silent`) |
| `handoff` | Stopped at the standoff facing the capsule | `aboard`: `return` |
| `return` | Route home | Home reached: `arrived` |
| `arrived` | Speed request `stop` | |

A stop or manual control pauses the mission; `resume` or `override_off` carries on from the same phase. Needs `--vision` for the approach; without it the mission orbits and searches only.

### POST /api/watch
`{"on": true}` or `{"on": false}`. Watch mode (class demo, 23 Nov 2026). On: any mission ends, a stop is cleared, and the vessel sits still. Whenever Vision has a capsule track the approach starts by itself, goes round cones, and stops at the standoff facing the capsule; moved or set down again in view, it approaches again. A lost capsule or silent Vision ends that approach with no latch, and the vessel sits and watches again. Stop latches as always; `/api/resume` and `/api/override_off` return to watching. Off: the vessel stops and stays. `/api/state` carries `"watch": true|false`. 409 without `--vision`.

### POST /api/position
Body `{"source": "gps" | "odometry"}`. Answers `{"ok": true, "nav_position": ...}`; 409 for `gps` without `--l4`.

Which position Navigation steers by, with that source's presets (3 m arrival on GPS). A target in hand gets a new leg from where the new source puts the vessel.

### GET /api/state
Answers the current state. The fields the HMI needs:

| Field | Meaning |
|---|---|
| `mode` | `"manual"`, `"auto"`, or `"stopped"` |
| `latched` | true while a stop is held |
| `latch_reason` | `"stop"`, `"heartbeat lost"`, `"capsule lost"`, `"vision silent"`, `"helm error"` (a helm tick raised; the rover was sent a stop; `last_tick_error` says what, `tick_errors` counts them; resume tries again), or null |
| `heartbeat` | `{"armed": bool, "age_s": seconds since the last heartbeat or null, "timeout_s": the limit in force (`--heartbeat-s`, default 1.0; 86400 when off), "limit": "on" or "off" (`--heartbeat-s off`: a lost heartbeat never stops the vessel)}` |
| `command` | the NavCommand above |
| `progress` | `status` (`idle`, `underway`, `arrived`, `stalled`, `no_fix`), `waypoint_index`, `waypoint_count`, `range_m`, `bearing_deg_true`, `cross_track_m` (positive to starboard of the leg), `heading_cmd_deg_true`, `heading_error_deg`, `heading_reached`, `closing` (true, false, or null before the first window), `speed_request`, `miss_m` (how far off the last finished waypoint was), `eta_s`, `xte_alert_m`, `active_alerts` |
| `alerts` | the latest 20: `{"level": "info" | "warn" | "critical", "code", "text", "time_utc"}`. Codes: `waypoint_passed`, `replan`, `heading_not_reached`, `off_track`, `stalled` (speed request forced to `stop`; resume or send a new target), `fix_stale` (no fresh position or heading; `stop` until one arrives), `gps_accuracy` (warn: GPS accuracy wider than the arrival radius; nothing stops), `mission` (phase changes), `capsule_seen`, `capsule_recall`, `capsule_look`, `capsule_in_sight`, `capsule_lost`, `search_done`, `vision_silent`, `mission_no_vision`, `ais_give_way`, `ais_stop`, `ais_stand_on`, `ais_close_quarters`, `ais_clear` |
| `vessel` | `{"kind": "rover" | "sim", "phase"}`: the stand in following the command (rover phases `turning`, `driving`, `idle`, `manual`, `stopped`) |
| `target`, `route` | the current waypoint `[lat, lon]` or null, and the whole route |
| `guidance` | kept for one release, use `progress`: null, or `{"status", "range_m", "bearing_true", "heading_error"}` |
| `lat`, `lon` | where navigation thinks the vessel is |
| `heading_true` | degrees true |
| `v`, `r` | speed in m/s, turn rate in rad/s (positive left) |
| `thrust`, `steer` | manual input, or in auto what the stand in is doing (test page only) |
| `deadman` | true in manual when no input has arrived for 1.0 s |
| `link`, `error`, `feedback`, `feedback_age` | the link to the rover's board and its last report |
| `relay` | null, or with `--relay` the L10 relay to CLDP: `{"port", "clients", "lines", "hdt"}` |
| `nav_position` | what Navigation steers by: `"gps"` (`--l4 --gps`), `"odometry"` (`--gyro`) or `"sim"` |
| `gnss` | null, or with `--l4` what CLDP gave: `{"source": "cldp" or "fake", "fake", "has_fix", "lat", "lon", "accuracy_m", "fix_age_s", "compass_true" (as CLDP gave it), "heading_true" (carried between compass readings by the gyro), "heading_age_s", "sog_m_s", "cog_true", "error"}`. `lat` and `lon` at the top are null under `--gps` until the first fix |
| `approach` | null without `--vision`, else `{"state": null, "approach" or "handoff", "standoff_m", "capsule_range_m", "capsule_bearing_true", "target_xy", "ended": why the last one ended, "out_of_sight": null, "recall" or "look"}` |
| `mission` | `{"phase": null or one of the phases above, "drop", "home", "search_centre", "capsule_at" (each [lat, lon] or null; `capsule_at` is where the capsule was last seen), "laps" (orbits or search patterns done in this phase), "ended" (why the last mission ended), "orbit_radius_m", "search_spacing_m", "search_radius_m"}` |
| `obstacles` | `{"action": null, "around" (going round an obstacle) or "blocked" (stopped, no way round), "side": "starboard" or "port", "heading_deg_true", "turn_deg", "confirmed": [{"x", "y", "frames"}], "path"}`. x, y are metres in the base frame (odometry). `path` is the plan round the obstacle as `[[lat, lon], ...]`: from the vessel, through the pass point or points still ahead, to where it rejoins the route; null when no plan is active (and always with `--dodge legacy`). Alerts: `obstacle_around`, `obstacle_clear`, `obstacle_blocked` |
| `obstacle_map` | null without `--vision`, else every obstacle remembered: `id`, `x`, `y` (base frame, metres), `frames`, `confirmed`, `last_t`, `range_m` (from the vessel), `lat`, `lon` (on the navigation map: the vessel's navigation position plus the obstacle's offset from the vessel in the base frame), `bearing_true` (from the vessel), `age_s` (since it was last seen) |
| `capsule_memory` | null without `--vision` or until a capsule has been seen (cleared at each mission start and at Reset), else where it was last seen: `{"lat", "lon", "age_s" (since the last sighting), "tracked" (true while Vision is seeing it now, false while it is only remembered), "fresh" (false once older than 90 s: no longer used to steer), "range_m", "bearing_true" (from the vessel)}` |
| `ais` | `{"action": null, "give_way" (turning), "give_way_stop", "stand_on" or "close_quarters" (stand on vessel stopped), "against": mmsi, "heading_deg_true": the give way heading, "turn_deg", "targets": [...]}`. Each target: `mmsi`, `name`, `lat`, `lon`, `sog_m_s`, `cog_true`, `range_m`, `bearing_true`, `bearing_rel_deg`, `role` (`head_on`, `overtaking` (we overtake it), `overtaken`, `crossing_starboard`, `crossing_port`, `stationary`), `cpa_m`, `tcpa_s` (if we hold the route's heading), `danger`, `xy`. Empty without `--l4` |
| `origin`, `track` | `[lat, lon]` the map metres are measured from (the first GPS fix, moved by Reset), and the path so far as `[east_m, north_m]` points from it: one every 0.10 m, the last 600 (60 m, 197 ft), rounded to the centimetre |
| `gps_xy`, `odometry_xy` | Where each source puts the vessel on the map, in metres from the origin; null when that source is not there |
| `vision.silent_s` | seconds without a Vision message before Vision counts as `"silent"` (`--vision-silent-s`, default 1.0; the launcher passes 3.0). Silent during the approach latches `"vision silent"` |
| `recording` | null with no run recording, else `{"file": "run_<time>.jsonl", "on": bool, "lines": lines written, "dropped": lines dropped because the queue was full, "failures": records that could not be built, "error": the last error or null, "build_ms": time to build and encode the last state line}`. `on` false after a write error or 20 failures; the helm carries on |

Under `--gps`, `/api/target`, `/api/route` and `/api/override_off` answer 409 with `"no GPS fix yet"` (or `"no position"`) until CLDP has given a fix.

## Run log

Helm flags added 19 Nov 2026: `--heartbeat-s SECONDS|off`, `--vision-silent-s SECONDS` (default 1.0), `--record` / `--no-record` (default: on whenever the CSV log is on).

`helm_<time>.csv`, one row a tick. The columns are `Station.LOG_COLUMNS` in `helm.py`; columns are only ever added at the end. Added 18 Nov 2026: `mission_phase`, `latch_reason`, `battery_v` (the driver board's battery reading in volts; empty when the board has not reported), `dodge_action` (`around`, `blocked` or empty), `last_alert` (the text of the newest alert, commas and line breaks replaced by spaces).

`run_<time>.jsonl` (19 Nov 2026, same time stamp and folder as the CSV): the full run recording, one JSON object a line, for rebuilding a run at home. `arknav/record.py` lists the kinds:

- `{"kind": "header", "wall": epoch seconds, "t": monotonic, "argv": [...], "settings": {...}}`: first line. `settings` holds every parameter set in force as plain dicts (guidance and its presets, progress and its presets, vision, colregs, obstacles, dodge kind, mission and its presets, approach, capsule memory, corridor, heartbeat, vessel drive, position source, imu, origin). A setting that cannot be written is its repr.
- `{"kind": "state", "wall", "t", "state": {...}}`: every tick, `state` is the `/api/state` reply without `track`.
- `{"kind": "post", "wall", "t", "path", "body", "code", "reply", "client"}`: every POST the helm answers, heartbeats and manual helm inputs included; `body` null for a body that was not JSON.
- `{"kind": "ais", "wall", "t", "targets": [...]}`: the AIS targets as L4 gave them, each time they change.
- `{"kind": "detection", "wall", "t", "frame_id", "detection": {...}, "sighting": {...} or null, "used": bool}`: each new Vision detection.

Lines go on a queue of 2000; a full queue drops the line and counts it. One thread writes, flushes every 1 s and calls fsync every 2 s.

### POST /api/reset (not for the HMI)
Internal to the dev page: sim back to the origin, track and target cleared, latch released. An optional `{"heading_true": deg}` sets the true heading the vessel points at from now on (the gyro only measures turns); the answer carries the `heading_true` in use. Refused with 403 unless the request carries `X-Helm-Page: 1`, and always refused under `--api-only`.
