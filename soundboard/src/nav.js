// Navigator: turns a tap on the camera picture into a point on the floor and drives Beni to it.
// Position comes from the daemon's odometry (wheel encoders + IMU); the head angle from the gimbal.
//
// Picture -> floor: a pinhole ray through the tapped pixel, intersected with the floor plane using the
// lens height the daemon reports. A tap above the horizon has no floor point: Beni turns to face it.
// When the mapper is running, its depth map gives the point instead (see main.js).

import { readFileSync } from 'node:fs';

const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));
const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));

export const CAMERA = {
  // across the 4:3 picture, estimated by mapper/calibrate.py
  hfovDeg: JSON.parse(readFileSync(new URL('../mapper/camera.json', import.meta.url))).hfov_deg,
  aspect: 4 / 3,
};

// Tapped pixel (0..1, origin top-left) -> ray in the camera frame: right, down, forward.
export function pixelRay(x, y, cam = CAMERA) {
  const f = 0.5 / Math.tan((cam.hfovDeg / 2) * Math.PI / 180); // focal length in picture widths
  return { right: (x - 0.5) / f, down: (y - 0.5) / (f * cam.aspect), fwd: 1 };
}

export class Nav {
  constructor({ beni, log, cap }) {
    this.beni = beni;
    this.log = log;
    this.cap = cap; // stick fraction
    this.maxGoal = 6; // metres: farthest floor point a tap may ask for
    this.phase = 'idle'; // idle | turning | driving | arrived | blocked
    this.path = []; // remaining waypoints [{x, y}]
    this.heading = null; // target heading for a turn-to-face
    this.by = null;
    this.trail = [];
    setInterval(() => this.tick(), 50);
  }

  get goal() { return this.path.length ? this.path[this.path.length - 1] : null; }
  get active() { return this.phase === 'turning' || this.phase === 'driving'; }

  // -> { point: {x, y} } on the floor, or { heading } when the tap is above the horizon.
  pixelToFloor(x, y) {
    const cp = this.beni.camPose;
    if (!cp) return null;
    const r = pixelRay(x, y);
    // level the ray with the head IMU: undo roll (about forward), then pitch (about right)
    const right = r.right * Math.cos(cp.roll) - r.down * Math.sin(cp.roll);
    const d1 = r.right * Math.sin(cp.roll) + r.down * Math.cos(cp.roll);
    const fwd = r.fwd * Math.cos(cp.pitch) + d1 * Math.sin(cp.pitch);
    const down = d1 * Math.cos(cp.pitch) - r.fwd * Math.sin(cp.pitch);
    const heading = wrap(cp.yaw - Math.atan2(right, fwd));
    if (down <= 0.02) return { heading };
    const t = this.beni.lensHeight / down;
    let f = fwd * t, rt = right * t;
    const d = Math.hypot(f, rt);
    if (d > this.maxGoal) { f *= this.maxGoal / d; rt *= this.maxGoal / d; }
    return { point: { x: cp.x + f * Math.cos(cp.yaw) + rt * Math.sin(cp.yaw), y: cp.y + f * Math.sin(cp.yaw) - rt * Math.cos(cp.yaw) } };
  }

  goTo(path, by) {
    this.path = path.map((p) => ({ x: p.x, y: p.y }));
    this.heading = null;
    this.by = by;
    this.phase = 'driving';
    const g = this.goal;
    this.log(`nav: go to (${g.x.toFixed(2)}, ${g.y.toFixed(2)}) via ${path.length} point(s), by ${by}`);
  }

  face(heading, by) {
    this.path = [];
    this.heading = heading;
    this.by = by;
    this.phase = 'turning';
  }

  cancel() {
    if (this.active) this.beni.drive(0, 0);
    this.path = [];
    this.heading = null;
    this.phase = 'idle';
    this.by = null;
  }

  finish(phase) {
    this.beni.drive(0, 0);
    this.phase = phase;
    this.path = [];
    this.heading = null;
    this.log('nav:', phase);
  }

  tick() {
    const b = this.beni;
    const pose = b.pose;
    if (pose) {
      const last = this.trail[this.trail.length - 1];
      if (!last || Math.hypot(pose.x - last.x, pose.y - last.y) > 0.05) {
        this.trail.push({ x: pose.x, y: pose.y });
        if (this.trail.length > 600) this.trail.shift();
      }
    }
    if (!this.active) return;
    if (!pose || !b.connected || !b.standing) return this.finish('idle');
    // In the daemon's default drive mode the body steers under the camera heading, so steer by that.
    const yaw = b.camPose.yaw;

    if (this.phase === 'turning') {
      const err = wrap(this.heading - yaw);
      if (Math.abs(err) < 0.05) return this.finish('arrived');
      return b.drive(0, clamp(-1.5 * err, -1, 1) * this.cap); // stick + = right = yaw decreasing
    }

    while (this.path.length > 1 && Math.hypot(this.path[0].x - pose.x, this.path[0].y - pose.y) < 0.25) this.path.shift();
    const wp = this.path[0];
    const dist = Math.hypot(wp.x - pose.x, wp.y - pose.y);
    if (this.path.length === 1 && dist < 0.12) return this.finish('arrived');
    const err = wrap(Math.atan2(wp.y - pose.y, wp.x - pose.x) - yaw);
    const turn = clamp(-1.5 * err, -1, 1) * this.cap;
    const facing = Math.abs(err) < 0.6 ? Math.cos(err) ** 2 : 0; // turn in place when the goal is off to the side
    const fwd = this.cap * facing * clamp(dist / 0.6, 0.3, 1);
    const obs = b.obstacleCm;
    if (fwd > 0 && obs != null && obs < 50) return this.finish('blocked'); // the daemon holds forward at 0 here
    b.drive(fwd, turn);
  }

  summary() {
    return { phase: this.phase, goal: this.goal, path: this.path, by: this.by };
  }
}
