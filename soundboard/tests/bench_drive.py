#!/usr/bin/env python3
"""Regression on the original bench simulator (./start.sh bench > LOG): stand Beni through the bridge adapter,
drive it, and compare the pose the adapter works out from the camera with the simulator's true camera position
(the bench sim's 1 Hz log line).

  python3 tests/bench_drive.py LOG      on a freshly started stack (Beni sitting)
Exit status 1 when, after a leg, the position is off by more than --base metres + --tol of the true path driven so
far (odometry drifts with distance), or the heading by more than --tol-deg.
"""
import argparse, json, math, re, sys, time, urllib.request

ap = argparse.ArgumentParser()
ap.add_argument("log")
ap.add_argument("--daemon", default="http://127.0.0.1:8767")
ap.add_argument("--base", type=float, default=0.05, help="position error allowed with nothing driven, metres")
ap.add_argument("--tol", type=float, default=0.10, help="plus this fraction of the true path driven so far (measured on the bench "
                "floor: 3 to 10 %% of the distance, reading short)")
ap.add_argument("--tol-deg", type=float, default=10.0)
a = ap.parse_args()


def call(path, body=None):
    req = urllib.request.Request(a.daemon + path, data=None if body is None else json.dumps(body).encode(), headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=3) as r:
            return json.loads(r.read())
    except urllib.error.HTTPError as e:
        return json.loads(e.read())


def truth():
    """The simulator's own camera position, heading (body + head, degrees) and posture channel, from its last log line."""
    line = [l for l in open(a.log, errors="replace").read().splitlines() if l.startswith("[bench] ch0=") and l.endswith(" rad")][-1]
    cam = re.search(r"cam (\S+) (\S+) (\S+)", line)
    hdg, head = float(re.search(r"hdg (\S+)", line).group(1)), float(re.search(r"head (\S+) rad", line).group(1))
    return float(cam.group(1)), float(cam.group(2)), float(cam.group(3)), hdg + math.degrees(head), int(re.search(r"ch5=(\d+)", line).group(1))


def odom():
    j, s = call("/api/odom"), call("/api/state")["data"]
    g = s["body_state"]["digest"].get("gimbal_01deg", 0) / 10
    return (j["data"]["x"], j["data"]["y"], math.degrees(j["data"]["yaw"]) - g) if j["ok"] else None   # camera heading


def drive(secs, **sticks):
    end = time.monotonic() + secs
    while time.monotonic() < end:
        call("/api/joystick/intent", {"forward": 0, "turn": 0, "gimbal_yaw": 0, "pitch": 0, **sticks})
        time.sleep(0.05)
    time.sleep(2.5)     # stopped, and the simulator's next log line written


wrap = lambda d: (d + 180) % 360 - 180
failed = []
check = lambda name, ok, text: (print(f"{'ok  ' if ok else 'FAIL'} {name}: {text}"), failed.append(name) if not ok else None)

s = call("/api/state")["data"]
check("link", s["body_state"]["link"]["connected"], f"bridge holds Beni: {s['bridge']['status'].get('ucp')}, {s['bridge']['fps']} pictures/s")
check("no pose sitting", odom() is None and truth()[4] == 562, f"ch5 {truth()[4]}, odom {call('/api/odom').get('error')}")
r = call("/api/stand", {"stand": False})
check("sit refused while sitting", not r["ok"], r.get("error"))
r = call("/api/stand", {"stand": True})
t0 = time.monotonic()
while time.monotonic() - t0 < 30 and odom() is None:
    time.sleep(0.5)
time.sleep(2.0)
check("stand", r["ok"] and odom() is not None and truth()[4] == 546, f"ch5 {truth()[4]}, pose after {time.monotonic() - t0 - 2:.0f} s, lens {truth()[2]:.3f} m (adapter says {s['body_state']['digest']['camera_lens_height_cm'] / 100:.2f})")
for name in ("tilt_curious", "crouch_shy"):
    r = call("/api/gesture", {"kind": name})
    check(f"{name} refused", not r["ok"], r.get("error"))
r = call("/api/topic/send", {"topic": "/cmd/audio/op_req", "data": {"operation_type": 0}})
check("speaker refused", not r["ok"], r.get("error"))

legs = [("still 5 s", 5, {}), ("forward", 4, dict(forward=0.4)), ("turn right", 3, dict(turn=0.5)), ("forward", 4, dict(forward=0.4)),
        ("head right", 2, dict(gimbal_yaw=0.5)), ("turn left", 3, dict(turn=-0.5)), ("back", 3, dict(forward=-0.4))]
T0, O0 = truth(), odom()
c0, s0 = math.cos(math.radians(T0[3] - O0[2])), math.sin(math.radians(T0[3] - O0[2]))   # the adapter's frame starts at the stand
path, last = 0.0, T0
for name, secs, sticks in legs:
    drive(secs, **sticks)
    T, O = truth(), odom()
    path, last = path + math.hypot(T[0] - last[0], T[1] - last[1]), T
    tx, ty = T[0] - T0[0], T[1] - T0[1]
    ox, oy = (O[0] - O0[0]) * c0 - (O[1] - O0[1]) * s0, (O[0] - O0[0]) * s0 + (O[1] - O0[1]) * c0
    err, herr = math.hypot(ox - tx, oy - ty), wrap((O[2] - O0[2]) - (T[3] - T0[3]))
    b = call("/api/state")["data"]["bridge"]
    check(name, err <= a.base + a.tol * path and abs(herr) <= a.tol_deg,
          f"true ({tx:+.2f}, {ty:+.2f}) m {wrap(T[3] - T0[3]):+.0f} deg | camera says ({ox:+.2f}, {oy:+.2f}) m {wrap(O[2] - O0[2]):+.0f} deg | off {err:.2f} m (allowed {a.base + a.tol * path:.2f} after {path:.1f} m) {herr:+.0f} deg | floor points {b['floor_points']}, lost {b['lost']}")
r = call("/api/gesture", {"kind": "shake_head"})
check("shake_head accepted", r["ok"], r.get("error", ""))
time.sleep(2)
r = call("/api/stand", {"stand": False})
time.sleep(6)
check("sit", r["ok"] and truth()[4] == 562 and odom() is None, f"ch5 {truth()[4]}")
print("FAILED: " + ", ".join(failed) if failed else "all passed")
sys.exit(1 if failed else 0)
