// Navigator: drives Beni to a destination by following headings.
//
// The destination is a point on the map. While driving, the mapper's planner is asked again and again
// (the map keeps changing as Beni moves) which way to go now; this file only turns that heading into
// stick commands. Beni only drives over floor the map has seen: when the map does not reach the destination
// yet, the route ends at the mapped spot nearest it, and carries on as the pictures from there extend the map.
// `reflex` (set by the server from Jev's reads of the camera picture) can slow, stop or veer the drive.
//
// Picture -> floor for taps: a pinhole ray through the pixel, levelled with the head IMU, intersected with
// the floor plane at the lens height. A tap above the horizon has no floor point: Beni turns to face it.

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
  constructor({ beni, mapper, log, cap }) {
    this.beni = beni;
    this.mapper = mapper;
    this.log = log;
    this.cap = cap; // stick fraction
    this.maxGoal = 6; // metres: farthest floor point a tap may ask for
    this.phase = 'idle'; // idle | turning | driving | arrived | blocked
    this.dest = null; // {x, y} being driven to
    this.steer = null; // heading being followed now (rad, counter-clockwise)
    this.route = null; // 'map' (the route reaches the destination) | 'partial' (it ends short, at the edge of what is mapped) | 'none'
    this.looked = null; // the mapper's picture count when Beni began looking from the end of a partial route
    this.path = []; // the planner's current route, for the map picture
    this.end = null; // where the route ends (the free cell nearest the destination)
    this.note = '';
    this.by = null;
    this.reflex = null; // () => { speed: 0..1, veer: -1 | 0 | 1 (+ = right), why } | null
    this.asking = false;
    this.trail = [];
    setInterval(() => this.tick(), 50);
    setInterval(() => this.replan(), 300);
  }

  get goal() { return this.dest; }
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

  goTo(dest, by) {
    this.dest = { x: dest.x, y: dest.y };
    this.end = null;
    this.path = [];
    this.steer = null;
    this.route = null;
    this.note = '';
    this.by = by;
    this.phase = 'driving';
    this.log(`nav: go to (${dest.x.toFixed(2)}, ${dest.y.toFixed(2)}), by ${by}`);
    this.replan();
  }

  face(heading, by) {
    this.dest = null;
    this.path = [];
    this.steer = heading;
    this.by = by;
    this.note = '';
    this.phase = 'turning';
  }

  cancel() {
    if (this.active) this.beni.drive(0, 0);
    this.dest = this.steer = this.route = this.end = this.by = null;
    this.path = [];
    this.note = '';
    this.phase = 'idle';
  }

  finish(phase) {
    this.beni.drive(0, 0);
    this.phase = phase;
    this.dest = this.steer = this.route = this.end = null;
    this.path = [];
    this.log('nav:', phase);
  }

  // Ask the planner which way to go from here. Runs all the time while driving.
  async replan() {
    if (this.phase !== 'driving' || this.asking) return;
    const pose = this.beni.pose, dest = this.dest;
    if (!pose) return;
    this.asking = true;
    const obs = this.beni.obstacleCm; // the robot's range sensor, straight ahead of the body: into the map
    if (obs != null) await this.mapper.measured(pose, obs / 100);
    const r = await this.mapper.heading(pose, dest);
    this.asking = false;
    if (this.phase !== 'driving' || this.dest !== dest) return; // cancelled or re-aimed meanwhile
    const route = r ? (r.reached ? 'map' : 'partial') : 'none';
    if (route !== this.route) this.log(`nav: ${{ map: 'the map has a route to it', partial: 'the map reaches part of the way so far', none: 'nothing mapped here yet' }[route]}`);
    this.route = route;
    this.steer = r ? r.heading : null;
    this.path = r ? r.path : [];
    this.end = r ? r.end : null;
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
    if (!b.connected || !b.standing) return this.finish('idle');
    // No pose for now (the camera lost the room for a picture or more): stand still and keep the goal.
    if (!pose || !b.camPose) return b.drive(0, 0);
    // In the daemon's default drive mode the body steers under the camera heading, so steer by that.
    const yaw = b.camPose.yaw;

    if (this.phase === 'turning') {
      const err = wrap(this.steer - yaw);
      if (Math.abs(err) < 0.05) return this.finish('arrived');
      return b.drive(0, clamp(-1.5 * err, -1, 1) * this.cap); // stick + = right = yaw decreasing
    }

    if (this.steer == null) return b.drive(0, 0); // nothing mapped around Beni yet: wait for the first pictures
    const dist = Math.hypot(this.end.x - pose.x, this.end.y - pose.y);
    if (dist < 0.15) {
      if (this.route === 'map') return this.finish('arrived');
      // At the end of what is mapped, short of the destination: look toward it. The map grows from the
      // pictures taken here; when two more have come in and there is still no way on, it is blocked.
      const err = wrap(Math.atan2(this.dest.y - pose.y, this.dest.x - pose.x) - yaw);
      if (Math.abs(err) >= 0.05) { this.looked = null; return b.drive(0, clamp(-1.5 * err, -1, 1) * this.cap); }
      const frames = this.mapper.map?.frames;
      this.looked ??= frames;
      if (frames >= this.looked + 2) return this.finish('blocked');
      return b.drive(0, 0);
    }
    this.looked = null;
    const err = wrap(this.steer - yaw);
    let turn = clamp(-1.5 * err, -1, 1) * this.cap;
    const facing = Math.abs(err) < 0.6 ? Math.cos(err) ** 2 : 0; // turn in place when the heading is off to the side
    let fwd = this.cap * facing * clamp(dist / 0.6, 0.3, 1);
    // When the robot's range sensor reads under 50 cm the daemon holds forward at 0; the reading goes into
    // the map (replan), and the route turns away from it.
    const rx = this.reflex?.();
    this.note = rx?.why ?? '';
    if (rx) {
      fwd *= rx.speed;
      if (rx.veer) turn = clamp(turn + rx.veer * 0.6 * this.cap, -this.cap, this.cap);
    }
    b.drive(fwd, turn);
  }

  summary() {
    return { phase: this.phase, goal: this.dest, path: this.path, by: this.by, route: this.route, note: this.note };
  }
}
