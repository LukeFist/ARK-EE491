#!/usr/bin/env python3
"""
Phone GPS bridge - a phone browser as a live position source.

The phone joins nothing and installs nothing: it opens a page served by this
machine and posts its own sensor readings back. Typical use is the phone
sharing a hotspot that this computer has joined, so the two sit on one subnet
with no internet anywhere in the path.

    phone (hotspot, gateway 192.168.43.1)
      |  browser -> https://192.168.43.x:8443/
      |  geolocation + compass + accelerometer
      v  POST /fix  {lat, lon, speed, heading, compass, still}
    this computer -> FixSource.sentences() -> $GPRMC $GPGGA $GPVTG $HCHDT
                                              on the NMEA bus

The phone is standing in for a GPS/IMU chip on a microcontroller, and this
module is its driver. It emits what that chip emits: NMEA sentences, and
nothing else. The fusion below - Doppler speed first, position difference
second, the at-rest gate, compass versus course - is what the MCU does
before it puts a sentence on the bus; the sentence is all that leaves. The
at-rest flag and the accelerometer spread are how it decides, and are on no
sentence, because they are not standard NMEA.

Why HTTPS with a throwaway certificate: browsers only hand out geolocation and
motion sensors in a secure context, and a LAN address over plain http is not
one. The certificate here is self-signed, so the phone shows a warning the
first time; accepting it makes the origin trusted enough for those APIs. It is
generated on demand, names every local address this machine has, and is
rewritten whenever those addresses change.

What the phone's sensors are actually good for
----------------------------------------------
speed     The GNSS receiver measures it from carrier Doppler shift and reports
          it as coords.speed. That is the only trustworthy source. When it is
          null - the phone is still, or the platform withholds it - this module
          falls back to differencing positions over a few seconds. It does not
          integrate the accelerometer: double-integrating a phone-grade IMU
          drifts tens of m/s within a minute, so a derived speed would be pure
          fiction long before the capsule got anywhere.

course    coords.heading is course over ground from the GNSS, valid only while
          actually moving. The position difference above supplies a fallback.

heading   The magnetometer, levelled by the accelerometer, gives a compass
          bearing that works standing still. This is the one place the
          accelerometer genuinely contributes, and it maps onto the AIS true
          heading field, which is a different quantity from course over ground.

still     Variance of accelerometer magnitude separates a phone at rest from
          one being carried. Used only to zero out the metre-scale random walk
          a stationary GNSS reports as one or two knots - never to override a
          speed large enough to be real.

Standalone:  python -m mock.sensors.phone_gps
"""

import collections
import datetime
import ipaddress
import json
import socket
import ssl
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from CLDP.nav.geo import bearing_deg, distance_m
from CLDP.nmea import gnss
from CLDP.nmea.bus import Bus
from mock.sensors import qr

DEFAULT_PORT = 8443
CERT_FILE = Path(__file__).with_name("phone_gps_cert.pem")
KEY_FILE = Path(__file__).with_name("phone_gps_key.pem")

MPS_TO_KNOTS = 1.943844

# How far back to look when deriving speed from position. Short windows drown
# in GNSS noise; long ones smear a turn into a straight line. A few seconds is
# the usual compromise for something moving at walking-to-boat speeds.
MOTION_WINDOW_S = 5.0

# A position difference is only believable once it exceeds the noise it sits
# in, so the derived speed ignores anything smaller than the reported accuracy
# or this floor, whichever is larger.
MOTION_FLOOR_M = 5.0

# Above this, a speed is too large to be GNSS jitter, so the at-rest gate
# leaves it alone even if the accelerometer disagrees.
STILL_MAX_KNOTS = 2.0

# The magnetometer measures magnetic north. AIS true heading wants true north,
# and the two differ by the local declination - some degrees west in Kentucky.
# Set this to the local value (east positive) to correct the compass feed.
MAGNETIC_DECLINATION = 0.0

# Hotspot subnets worth offering first. Android hands out 192.168.43.x, an
# iPhone personal hotspot 172.20.10.x, Windows internet sharing 192.168.137.x.
HOTSPOT_PREFIXES = ("192.168.43.", "172.20.10.", "192.168.137.")


# -------------------------------------------------------------- addressing --

def lan_addresses():
    """Every IPv4 address of this machine, hotspot subnets first.

    The server binds all interfaces regardless, so this ordering only decides
    which URL to put in front of the user. On a laptop with Wi-Fi plus
    Ethernet plus a VPN that is the difference between working on the first
    try and a puzzling timeout.
    """
    found = []

    # The address the default route would use, which is the hotspot one once
    # this machine has joined the phone. connect() on a UDP socket sends no
    # packets; it only resolves the route.
    probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        probe.connect(("8.8.8.8", 80))
        found.append(probe.getsockname()[0])
    except OSError:
        pass
    finally:
        probe.close()

    try:
        for info in socket.getaddrinfo(socket.gethostname(), None,
                                       socket.AF_INET):
            found.append(info[4][0])
    except socket.gaierror:
        pass

    unique = []
    for address in found:
        if address not in unique and not address.startswith("127."):
            unique.append(address)
    unique.sort(key=lambda a: not a.startswith(HOTSPOT_PREFIXES))
    return unique or ["127.0.0.1"]


# ------------------------------------------------------------- certificate --

def _cert_covers(addresses):
    """True if the stored certificate is still valid for these addresses."""
    if not (CERT_FILE.exists() and KEY_FILE.exists()):
        return False
    try:
        from cryptography import x509
        cert = x509.load_pem_x509_certificate(CERT_FILE.read_bytes())
        expires = getattr(cert, "not_valid_after_utc", None)
        if expires is None:
            # cryptography before 42, which is what Debian and Raspberry Pi
            # OS package, only has the naive UTC form. Without this the
            # check always failed and the phone met a new certificate
            # warning on every start.
            expires = cert.not_valid_after.replace(
                tzinfo=datetime.timezone.utc)
        if expires < datetime.datetime.now(datetime.timezone.utc):
            return False
        san = cert.extensions.get_extension_for_class(
            x509.SubjectAlternativeName).value
        named = {str(ip) for ip in san.get_values_for_type(x509.IPAddress)}
        return set(addresses) <= named
    except Exception:
        return False


def ensure_cert(addresses):
    """Write a self-signed certificate naming every given address.

    The addresses go in as SubjectAlternativeName IPAddress entries. A browser
    asked for https://192.168.43.101 matches against those and nothing else -
    a common name or a DNS entry will not satisfy it.
    """
    if _cert_covers(addresses):
        return CERT_FILE, KEY_FILE

    from cryptography import x509
    from cryptography.hazmat.primitives import hashes, serialization
    from cryptography.hazmat.primitives.asymmetric import ec
    from cryptography.x509.oid import NameOID

    key = ec.generate_private_key(ec.SECP256R1())
    name = x509.Name([
        x509.NameAttribute(NameOID.COMMON_NAME, "ARK phone GPS bridge")])
    now = datetime.datetime.now(datetime.timezone.utc)
    cert = (x509.CertificateBuilder()
            .subject_name(name)
            .issuer_name(name)
            .public_key(key.public_key())
            .serial_number(x509.random_serial_number())
            .not_valid_before(now - datetime.timedelta(days=1))
            .not_valid_after(now + datetime.timedelta(days=365))
            .add_extension(x509.SubjectAlternativeName(
                [x509.IPAddress(ipaddress.ip_address(a)) for a in addresses]),
                critical=False)
            .add_extension(x509.BasicConstraints(ca=False, path_length=None),
                           critical=True)
            .sign(key, hashes.SHA256()))

    CERT_FILE.write_bytes(cert.public_bytes(serialization.Encoding.PEM))
    KEY_FILE.write_bytes(key.private_bytes(
        encoding=serialization.Encoding.PEM,
        format=serialization.PrivateFormat.PKCS8,
        encryption_algorithm=serialization.NoEncryption()))
    return CERT_FILE, KEY_FILE


# -------------------------------------------------------------- phone page --

PAGE = """<!doctype html>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>ARK phone GPS</title>
<style>
 body{margin:0;font:16px system-ui,-apple-system,sans-serif;
      background:#10161f;color:#e8edf4;padding:20px}
 h1{font-size:14px;letter-spacing:.14em;text-transform:uppercase;
    color:#7f93ad;font-weight:600;margin:0 0 18px}
 .fix{font:600 30px/1.35 ui-monospace,Consolas,monospace;
      word-break:break-all;margin-bottom:16px}
 .row{display:flex;justify-content:space-between;padding:9px 0;
      border-top:1px solid #22303f;font-size:15px}
 .row span:first-child{color:#7f93ad}
 .row span:last-child{font-family:ui-monospace,Consolas,monospace}
 button{margin-top:18px;width:100%;padding:15px;border:0;border-radius:8px;
        background:#2d6cdf;color:#fff;font:600 16px system-ui,sans-serif}
 #state{margin-top:20px;padding:12px 14px;border-radius:8px;
        background:#182433;font-size:14px;line-height:1.45}
 .bad{background:#3a1d22 !important;color:#ffc4cd}
 .good{background:#16301f !important;color:#a8e6bd}
 h2{font-size:13px;letter-spacing:.14em;text-transform:uppercase;
    color:#7f93ad;font-weight:600;margin:30px 0 6px}
 .tag{float:right;padding:2px 8px;border-radius:10px;font-size:11px;
      background:#5a3c12;color:#ffd58a;letter-spacing:.06em}
 .raw{margin:10px 0 0;padding:10px 12px;border-radius:8px;background:#0b1017;
      font:12px/1.5 ui-monospace,Consolas,monospace;white-space:pre-wrap;
      word-break:break-all;color:#9fd0ff}
 button.quiet{background:#22303f;margin-top:10px;padding:11px;font-size:14px}
 form label{display:flex;justify-content:space-between;align-items:center;
            padding:7px 0;border-top:1px solid #22303f;font-size:15px;
            color:#7f93ad}
 form input{width:55%;padding:8px;border:1px solid #2c3d51;border-radius:6px;
            background:#0b1017;color:#e8edf4;
            font:15px ui-monospace,Consolas,monospace}
 form input[type=checkbox]{width:22px;height:22px}
 #err{color:#ffc4cd;font-size:14px;margin-top:8px;white-space:pre-wrap}
 [hidden]{display:none !important}
</style>
<h1>ARK &mdash; phone position</h1>
<div class="fix" id="pos">waiting for a fix&hellip;</div>
<div class="row"><span>accuracy</span><span id="acc">&mdash;</span></div>
<div class="row"><span>speed (GNSS)</span><span id="spd">&mdash;</span></div>
<div class="row"><span>course (GNSS)</span><span id="crs">&mdash;</span></div>
<div class="row"><span>compass heading</span><span id="cmp">&mdash;</span></div>
<div class="row"><span>accelerometer</span><span id="mot">&mdash;</span></div>
<div class="row"><span>fixes sent</span><span id="cnt">0</span></div>
<button id="sensors" hidden>Enable compass and motion</button>
<div id="state">Starting&hellip;</div>

<div id="panel" hidden>
<h2>Sending as AIS <span class="tag" id="vtag" hidden></span></h2>
<div class="row"><span>MMSI</span><span id="v_mmsi"></span></div>
<div class="row"><span>name</span><span id="v_name"></span></div>
<div class="row"><span>call sign</span><span id="v_callsign"></span></div>
<div class="row"><span>class / ship type</span><span id="v_type"></span></div>
<div class="row"><span>size (bow stern port stbd)</span><span id="v_size"></span></div>
<div class="row"><span>position</span><span id="v_pos"></span></div>
<div class="row"><span>speed / course</span><span id="v_motion"></span></div>
<div class="row"><span>heading</span><span id="v_hdg"></span></div>
<div class="row"><span>report every</span><span id="v_every"></span></div>
<div class="row"><span>last sent</span><span id="v_sent"></span></div>
<div class="raw" id="v_raw" hidden></div>
<button class="quiet" id="v_rawbtn">Show raw NMEA</button>
<button class="quiet" id="editbtn">Change vessel info</button>
<form id="edit" hidden>
 <label>MMSI <input name="mmsi" inputmode="numeric"></label>
 <label>name <input name="name" maxlength="20"></label>
 <label>call sign <input name="callsign" maxlength="7"></label>
 <label>ship type <input name="ship_type" inputmode="numeric"></label>
 <label>to bow, m <input name="to_bow" inputmode="numeric"></label>
 <label>to stern, m <input name="to_stern" inputmode="numeric"></label>
 <label>to port, m <input name="to_port" inputmode="numeric"></label>
 <label>to starboard, m <input name="to_starboard" inputmode="numeric"></label>
 <label>report every, s <input name="report_s" inputmode="decimal"></label>
 <label>stop transmitting <input name="paused" type="checkbox"></label>
 <label>simulate motion <input name="simulate" type="checkbox"></label>
 <label>simulated speed, kn <input name="sim_sog" inputmode="decimal"></label>
 <label>simulated course, &deg; <input name="sim_cog" inputmode="decimal"></label>
 <label>simulated heading, &deg; <input name="sim_heading" inputmode="numeric"
        placeholder="follows course"></label>
 <div id="err"></div>
 <button type="submit">Save</button>
 <button type="button" class="quiet" id="cancel">Cancel</button>
</form>

<h2>Rover says</h2>
<div id="r_none" class="row"><span id="r_why">not listening</span><span></span></div>
<div id="r_rows" hidden>
<div class="row"><span>MMSI</span><span id="r_mmsi"></span></div>
<div class="row"><span>name</span><span id="r_name"></span></div>
<div class="row"><span>position</span><span id="r_pos"></span></div>
<div class="row"><span>speed / course</span><span id="r_motion"></span></div>
<div class="row"><span>heading</span><span id="r_hdg"></span></div>
<div class="row"><span>fix age / accuracy</span><span id="r_fix"></span></div>
<div class="row"><span>from this phone</span><span id="r_range"></span></div>
<div class="row"><span>last heard</span><span id="r_age"></span></div>
<div class="raw" id="r_raw" hidden></div>
<button class="quiet" id="r_rawbtn">Show raw NMEA</button>
</div>
</div>
<script>
var sent = 0;
var compass = null;    // degrees from north, magnetometer levelled by accel
var still = null;      // true when the accelerometer says nothing is moving
var accelSd = null;

function el(id){ return document.getElementById(id); }
function state(text, cls){
  var s = el('state');
  s.textContent = text;
  s.className = cls || '';
}
function fmt(value, digits, suffix){
  return (value === null || value === undefined)
    ? '\\u2014' : value.toFixed(digits) + suffix;
}

/* ---- compass -----------------------------------------------------------
   Two dialects. Safari hands over webkitCompassHeading already resolved to
   a bearing. Everyone else gives alpha, which counts anticlockwise from
   north, and only means north at all when the reading is absolute. Both
   assume the phone is roughly level, as any magnetometer compass does. */
function onOrient(e){
  var h = null;
  if (typeof e.webkitCompassHeading === 'number') {
    h = e.webkitCompassHeading;
  } else if (e.alpha !== null && e.alpha !== undefined &&
             (e.absolute === true || e.type === 'deviceorientationabsolute')) {
    var screenAngle = (window.screen.orientation &&
                       window.screen.orientation.angle) || 0;
    h = (360 - e.alpha + screenAngle) % 360;
  }
  if (h !== null) {
    compass = h;
    el('cmp').textContent = h.toFixed(0) + '\\u00b0';
  }
}

/* ---- at rest or not ----------------------------------------------------
   Not an attempt at velocity. Integrating this signal twice would drift
   hopelessly; its spread is only used to tell a phone lying on a table from
   one being carried, so a stationary GNSS wandering by a couple of metres
   does not show up as a couple of knots. A phone on a table sits near
   0.03 m/s2 of noise, a carried one well above 0.2. */
var mags = [];
function onMotion(e){
  var a = e.accelerationIncludingGravity;
  if (!a || a.x === null || a.x === undefined) { return; }
  mags.push(Math.sqrt(a.x * a.x + a.y * a.y + a.z * a.z));
  if (mags.length > 64) { mags.shift(); }
  if (mags.length < 32) { return; }
  var i, mean = 0, spread = 0;
  for (i = 0; i < mags.length; i++) { mean += mags[i]; }
  mean /= mags.length;
  for (i = 0; i < mags.length; i++) {
    spread += (mags[i] - mean) * (mags[i] - mean);
  }
  accelSd = Math.sqrt(spread / mags.length);
  still = accelSd < 0.12;
  el('mot').textContent = (still ? 'at rest' : 'moving') +
                          ' (' + accelSd.toFixed(2) + ' m/s\\u00b2)';
}

function attachSensors(){
  if ('ondeviceorientationabsolute' in window) {
    window.addEventListener('deviceorientationabsolute', onOrient);
  }
  window.addEventListener('deviceorientation', onOrient);
  window.addEventListener('devicemotion', onMotion);
}

/* iOS gates both sensors behind a permission prompt that only a real tap can
   raise, so the button exists solely for that platform. */
function gated(api){
  return window[api] && typeof window[api].requestPermission === 'function';
}
if (gated('DeviceOrientationEvent') || gated('DeviceMotionEvent')) {
  var button = el('sensors');
  button.hidden = false;
  button.addEventListener('click', function(){
    var asks = [];
    if (gated('DeviceOrientationEvent')) {
      asks.push(DeviceOrientationEvent.requestPermission());
    }
    if (gated('DeviceMotionEvent')) {
      asks.push(DeviceMotionEvent.requestPermission());
    }
    Promise.all(asks).then(function(results){
      if (results.indexOf('granted') >= 0) {
        attachSensors();
        button.hidden = true;
      } else {
        state('Motion access refused, so position still works but heading '
              + 'will come from GNSS course only.', 'bad');
      }
    });
  });
} else {
  attachSensors();
}

/* ---- the vessel this phone is, and the rover -----------------------------
   /state is asked once a second. It says what the generator last put on the
   air for this phone and what the rover's own stream says about the rover.
   The form posts only the fields that were changed. */
var DASH = fmt(null, 0, '');
var NUMBERS = ['mmsi', 'ship_type', 'to_bow', 'to_stern', 'to_port',
               'to_starboard', 'report_s', 'sim_sog', 'sim_cog', 'sim_heading'];
var TEXTS = ['name', 'callsign'];
var CHECKS = ['paused', 'simulate'];
var vessel = null;
var opened = {};

function put(id, text){ el(id).textContent = text; }
function deg(value){ return fmt(value, 0, '\u00b0'); }
function latlon(o){
  return (o.lat === null || o.lat === undefined) ? DASH
    : o.lat.toFixed(6) + ', ' + o.lon.toFixed(6);
}
function age(seconds){ return fmt(seconds, 0, ' s ago'); }
function rawToggle(button, box){
  el(button).addEventListener('click', function(){
    el(box).hidden = !el(box).hidden;
    el(button).textContent = el(box).hidden ? 'Show raw NMEA' : 'Hide raw NMEA';
  });
}
rawToggle('v_rawbtn', 'v_raw');
rawToggle('r_rawbtn', 'r_raw');

function showVessel(v){
  vessel = v;
  put('v_mmsi', v.mmsi);
  put('v_name', v.name || DASH);
  put('v_callsign', v.callsign || DASH);
  put('v_type', v['class'] + ' / ' + v.ship_type);
  put('v_size', [v.to_bow, v.to_stern, v.to_port, v.to_starboard].join(' ') + ' m');
  put('v_pos', v.has_fix ? latlon(v) : 'no fix yet');
  put('v_motion', fmt(v.sog_kn, 1, ' kn') + ' / ' + deg(v.cog_deg));
  put('v_hdg', deg(v.heading_deg));
  put('v_every', fmt(v.report_s, 0, ' s'));
  put('v_sent', v.sent ? v.sent + ' sentences, ' + age(v.sent_age_s) : 'nothing yet');
  put('v_raw', v.raw.length ? v.raw.join('\\n') : 'nothing sent yet');
  var tag = v.paused ? 'NOT TRANSMITTING' : (v.simulate ? 'SIMULATED' : '');
  el('vtag').hidden = !tag;
  put('vtag', tag);
}

function showRover(r){
  var none = !r || r.link_age_s === null || r.link_age_s === undefined;
  el('r_none').hidden = !none;
  el('r_rows').hidden = none;
  if (none) {
    put('r_why', r ? 'listening, nothing heard from the rover yet'
                   : 'not listening for the rover');
    return;
  }
  put('r_mmsi', r.mmsi);
  put('r_name', r.name || DASH);
  put('r_pos', r.has_fix ? latlon(r) : 'no fix');
  put('r_motion', fmt(r.sog_kn, 1, ' kn') + ' / ' + deg(r.cog_deg));
  put('r_hdg', deg(r.heading_deg));
  put('r_fix', fmt(r.fix_age_s, 0, ' s') + ' / ' + fmt(r.accuracy_m, 1, ' m'));
  put('r_range', fmt(r.range_m, 0, ' m') + ' at ' + deg(r.bearing_deg));
  put('r_age', age(r.link_age_s));
  put('r_raw', r.raw.length ? r.raw.join('\\n') : 'nothing heard yet');
}

function poll(){
  fetch('/state').then(function(r){ return r.json(); }).then(function(s){
    if (!s.vessel) { return; }       // served without a vessel: GPS only
    el('panel').hidden = false;
    showVessel(s.vessel);
    showRover(s.rover);
  }).catch(function(){});
}
setInterval(poll, 1000);
poll();

/* ---- changing it --------------------------------------------------------- */
function field(name){ return el('edit').elements[name]; }
function read(name){
  if (CHECKS.indexOf(name) >= 0) { return field(name).checked; }
  var text = field(name).value.trim();
  if (TEXTS.indexOf(name) >= 0) { return text.toUpperCase(); }
  if (text === '') { return null; }
  return isNaN(Number(text)) ? text : Number(text);
}
el('editbtn').addEventListener('click', function(){
  if (!vessel) { return; }
  NUMBERS.concat(TEXTS).forEach(function(name){
    var value = vessel[name];
    field(name).value = (value === null || value === undefined) ? '' : value;
  });
  CHECKS.forEach(function(name){ field(name).checked = vessel[name]; });
  NUMBERS.concat(TEXTS, CHECKS).forEach(function(name){
    opened[name] = read(name);
  });
  put('err', '');
  el('edit').hidden = false;
  el('editbtn').hidden = true;
});
function closeEdit(){
  el('edit').hidden = true;
  el('editbtn').hidden = false;
}
el('cancel').addEventListener('click', closeEdit);
el('edit').addEventListener('submit', function(e){
  e.preventDefault();
  var changes = {}, any = false;
  NUMBERS.concat(TEXTS, CHECKS).forEach(function(name){
    var value = read(name);
    if (value !== opened[name]) { changes[name] = value; any = true; }
  });
  if (!any) { closeEdit(); return; }
  if (changes.mmsi !== undefined &&
      !confirm('A new MMSI is a new vessel to every receiver. The old one '
               + 'stays on their maps until it times out. Change it?')) {
    return;
  }
  fetch('/vessel', {
    method: 'POST',
    headers: {'Content-Type': 'application/json'},
    body: JSON.stringify(changes)
  }).then(function(r){ return r.json(); }).then(function(answer){
    if (answer.ok) { closeEdit(); poll(); return; }
    put('err', Object.keys(answer.errors).map(function(k){
      return (k ? k + ': ' : '') + answer.errors[k];
    }).join('\\n'));
  }).catch(function(e){
    put('err', 'The computer did not answer: ' + e.message);
  });
});

/* ---- position ---------------------------------------------------------- */
function onFix(p){
  var c = p.coords;
  el('pos').textContent = c.latitude.toFixed(5) + ', ' + c.longitude.toFixed(5);
  el('acc').textContent = fmt(c.accuracy, 0, ' m');
  el('spd').textContent = fmt(c.speed === null ? null : c.speed * 1.943844,
                              1, ' kn');
  el('crs').textContent = fmt(c.heading, 0, '\\u00b0');
  fetch('/fix', {
    method: 'POST',
    headers: {'Content-Type': 'application/json'},
    body: JSON.stringify({
      lat: c.latitude, lon: c.longitude, accuracy: c.accuracy,
      speed: c.speed, heading: c.heading, altitude: c.altitude,
      compass: compass, still: still, accel_sd: accelSd, t: p.timestamp
    })
  }).then(function(){
    el('cnt').textContent = ++sent;
    state('Sending to the AIS generator.', 'good');
  }).catch(function(e){
    state('Fix acquired, but the computer did not answer: ' + e.message, 'bad');
  });
}
function onErr(e){
  state('Location unavailable (' + e.message + '). Check that location is '
        + 'switched on and that this site is allowed to use it.', 'bad');
}
if (!navigator.geolocation) {
  state('This browser has no geolocation API.', 'bad');
} else if (!window.isSecureContext) {
  state('Not a secure context, so the browser will refuse location. Open this '
        + 'page over https and accept the certificate warning.', 'bad');
} else {
  state('Allow location when prompted.');
  navigator.geolocation.watchPosition(onFix, onErr, {
    enableHighAccuracy: true, maximumAge: 0, timeout: 20000
  });
  // A sleeping phone stops reporting, which looks like a dead link from the
  // computer's side. Ask to stay awake; ignored where unsupported.
  if (navigator.wakeLock) {
    var keepAwake = function(){
      navigator.wakeLock.request('screen').catch(function(){});
    };
    keepAwake();
    document.addEventListener('visibilitychange', function(){
      if (document.visibilityState === 'visible') { keepAwake(); }
    });
  }
}
</script>
"""


# ------------------------------------------------------------ fix receiver --

class FixSource:
    """Serves the page, keeps the most recent fix, and hands it out.

    One lock guards the stored fix and a short history of positions. Fixes
    arrive about once a second, and only the newest position matters, so
    there is no queue to drain - the history exists purely to difference
    positions far enough apart for the result to mean something.
    """

    def __init__(self, port=DEFAULT_PORT):
        self.port = port
        self.addresses = []
        self._lock = threading.Lock()
        self._fix = None
        self._count = 0
        self._history = collections.deque()
        # Set by whoever makes a vessel of this phone (PhonePanel): what
        # /state shows and /vessel changes. None: the page is GPS only.
        self.panel = None
        self._server = None
        self._thread = None

    # -- lifecycle --

    def start(self):
        """Bring the server up. Returns the URL to open on the phone."""
        if self._server:
            return self.url()
        self.addresses = lan_addresses()
        cert, key = ensure_cert(self.addresses)
        source = self

        class Handler(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"

            def _send(self, code, body, ctype):
                data = body.encode("utf-8")
                self.send_response(code)
                self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(len(data)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(data)

            def do_GET(self):
                if self.path.startswith("/latest"):
                    self._send(200, json.dumps(source.latest() or {}),
                               "application/json")
                elif self.path.startswith("/state"):
                    panel = source.panel
                    self._send(200, json.dumps(
                        {} if panel is None else panel.state()),
                        "application/json")
                elif self.path in ("/", "/index.html"):
                    self._send(200, PAGE, "text/html; charset=utf-8")
                else:
                    self._send(404, "not found", "text/plain")

            def do_POST(self):
                if not self.path.startswith(("/fix", "/vessel")):
                    self._send(404, "not found", "text/plain")
                    return
                length = int(self.headers.get("Content-Length", 0))
                try:
                    payload = json.loads(self.rfile.read(length) or b"{}")
                except ValueError:
                    self._send(400, "bad json", "text/plain")
                    return
                if self.path.startswith("/vessel"):
                    panel = source.panel
                    errors = ({"": "no vessel is being served"}
                              if panel is None else panel.edit(payload))
                    self._send(400 if errors else 200, json.dumps(
                        {"ok": not errors, "errors": errors}),
                        "application/json")
                    return
                source._accept(payload)
                self._send(200, '{"ok":true}', "application/json")

            def log_message(self, *_args):
                pass  # a fix per second would bury anything worth reading

        class Server(ThreadingHTTPServer):
            # Windows happily lets a second process bind a port another one
            # already holds, then splits incoming connections between them -
            # so a forgotten generator left running in another window can
            # quietly swallow the phone's fixes. Refusing the reuse turns that
            # into an honest "address already in use" the caller can report.
            allow_reuse_address = False
            # A phone holds its connection open between fixes. Handler threads
            # must not outlive the server or keep the GUI from closing.
            daemon_threads = True
            block_on_close = False

        context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        context.load_cert_chain(cert, key)

        self._server = Server(("0.0.0.0", self.port), Handler)
        self._server.socket = context.wrap_socket(self._server.socket,
                                                  server_side=True)
        self._thread = threading.Thread(target=self._server.serve_forever,
                                        daemon=True)
        self._thread.start()
        return self.url()

    def stop(self):
        if self._server:
            self._server.shutdown()
            self._server.server_close()
            self._server = None
            self._thread = None

    @property
    def running(self):
        return self._server is not None

    def url(self, address=None):
        return "https://{}:{}/".format(
            address or (self.addresses or ["127.0.0.1"])[0], self.port)

    def urls(self):
        return [self.url(a) for a in self.addresses]

    # -- data --

    def _derive_motion(self, now, lat, lon, accuracy):
        """Speed and course from how far the phone has moved, or (None, None).

        Called with the lock held. The comparison runs against the oldest
        position still inside MOTION_WINDOW_S, because differencing two fixes
        a second apart mostly measures GNSS noise.
        """
        self._history.append((now, lat, lon, accuracy or 0.0))
        while (len(self._history) > 2
               and (now - self._history[0][0]).total_seconds()
               > MOTION_WINDOW_S):
            self._history.popleft()

        then, lat0, lon0, accuracy0 = self._history[0]
        seconds = (now - then).total_seconds()
        if seconds < 1.0:
            return None, None

        metres = distance_m(lat0, lon0, lat, lon)
        if metres <= max(accuracy0, accuracy or 0.0, MOTION_FLOOR_M):
            return None, None       # inside the noise, so not real movement
        return ((metres / seconds) * MPS_TO_KNOTS,
                bearing_deg(lat0, lon0, lat, lon))

    def _accept(self, payload):
        """Validate one posted fix and replace the stored one."""
        try:
            lat = float(payload["lat"])
            lon = float(payload["lon"])
        except (KeyError, TypeError, ValueError):
            return
        if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
            return

        def optional(key, scale=1.0):
            value = payload.get(key)
            try:
                return None if value is None else float(value) * scale
            except (TypeError, ValueError):
                return None

        accuracy = optional("accuracy")
        compass = optional("compass")
        if compass is not None:
            compass = (compass + MAGNETIC_DECLINATION) % 360.0
        now = datetime.datetime.now(datetime.timezone.utc)

        with self._lock:
            derived_sog, derived_cog = self._derive_motion(
                now, lat, lon, accuracy)
            self._count += 1
            self._fix = {
                "lat": lat,
                "lon": lon,
                "accuracy": accuracy,
                "sog": optional("speed", MPS_TO_KNOTS),   # phone reports m/s
                "cog": optional("heading"),               # GNSS course
                "compass": compass,                       # magnetometer
                "derived_sog": derived_sog,
                "derived_cog": derived_cog,
                "still": bool(payload.get("still")) if
                         payload.get("still") is not None else None,
                "accel_sd": optional("accel_sd"),
                "altitude": optional("altitude"),
                "received": now,
                "count": self._count,
            }

    def latest(self):
        """The newest fix as a plain dict, or None if none has arrived.

        Alongside the raw readings it resolves the three values a caller
        actually wants - sog, cog and heading - and says in 'motion_source'
        where each speed came from, so a display can be honest about whether
        it is showing a Doppler measurement or an inference.
        """
        with self._lock:
            if not self._fix:
                return None
            fix = dict(self._fix)

        # Doppler speed first, position difference second, nothing third.
        if fix["sog"] is not None:
            sog, source = fix["sog"], "GNSS"
        elif fix["derived_sog"] is not None:
            sog, source = fix["derived_sog"], "positions"
        else:
            sog, source = None, "none"

        # A phone at rest still reports a metre or two of wander per second.
        # Zero it, but only where the claimed speed is small enough that the
        # accelerometer could plausibly be right about it.
        if fix["still"] and sog is not None and sog < STILL_MAX_KNOTS:
            sog, source = 0.0, "at rest"

        cog = fix["cog"] if fix["cog"] is not None else fix["derived_cog"]
        if sog == 0.0:
            cog = None          # a course means nothing when nothing is moving

        fix["sog_best"] = sog
        fix["cog_best"] = cog
        # Heading is where it points, course is where it goes. The compass
        # knows the first even at a standstill; failing that, borrow the second.
        fix["heading_best"] = (fix["compass"] if fix["compass"] is not None
                               else cog)
        fix["motion_source"] = source
        fix["age"] = (datetime.datetime.now(datetime.timezone.utc)
                      - fix["received"]).total_seconds()
        fix["received"] = fix["received"].isoformat(timespec="seconds")
        return fix

    def speed_source(self):
        """Where the speed on the wire came from - GNSS, positions, at rest -
        for a readout to be honest about it. None before the first fix."""
        fix = self.latest()
        return None if fix is None else fix["motion_source"]

    def sentences(self):
        """The newest fix as the NMEA a GNSS/IMU chip would put on the bus.

        This is the output boundary. Everything latest() resolves - which
        speed to believe, whether the phone is at rest, compass or course
        for heading - is decided there and only the result is serialised.
        With no fix yet, or a stale one, the receiver says so the way a real
        one does: a void RMC rather than silence, or an old position dressed
        up as current.
        """
        fix = self.latest()
        now = datetime.datetime.now(datetime.timezone.utc)
        if fix is None:
            return gnss.no_fix_sentences(now)
        when = datetime.datetime.fromisoformat(fix["received"])
        return gnss.fix_sentences(
            when, fix["lat"], fix["lon"],
            sog=fix["sog_best"], cog=fix["cog_best"],
            heading=fix["heading_best"], accuracy_m=fix["accuracy"],
            altitude=fix["altitude"], valid=fix["age"] <= gnss.STALE_S)


# ------------------------------------------------------------- standalone --

def main():
    source = FixSource()
    source.start()
    bus = Bus()
    print("Open one of these on the phone, and accept the certificate warning:")
    for url in source.urls():
        print("   ", url)

    # The first address is the one the default route would use, so it is the
    # hotspot address once this machine has joined the phone. Scanning beats
    # typing a dotted quad and a port number into a phone keyboard.
    qr.enable_ansi()
    print()
    print(qr.to_ansi(qr.encode(source.url())))
    print("    scan for", source.url())
    print("\nSentences go to {} once a second. Ctrl-C to stop.\n".format(
        bus.address))

    seen = 0
    try:
        while True:
            threading.Event().wait(1.0)
            lines = source.sentences()
            bus.send(lines)
            fix = source.latest()
            if fix and fix["count"] != seen:
                seen = fix["count"]
                for line in lines:
                    print("      " + line)
                print("{:>4}  {:.5f}, {:.5f}  +/-{:>4.0f} m  {:>7}  "
                      "COG {:>5}  HDG {:>5}".format(
                          fix["count"], fix["lat"], fix["lon"],
                          fix["accuracy"] or 0,
                          "{:.1f} kn".format(fix["sog_best"])
                          if fix["sog_best"] is not None else "n/a",
                          "{:.0f}".format(fix["cog_best"])
                          if fix["cog_best"] is not None else "n/a",
                          "{:.0f}".format(fix["heading_best"])
                          if fix["heading_best"] is not None else "n/a"))
    except KeyboardInterrupt:
        source.stop()
        bus.close()


if __name__ == "__main__":
    main()
