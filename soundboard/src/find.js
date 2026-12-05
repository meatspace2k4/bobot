// Find a person. The robot's own detector does the seeing (device/data/tracking/target_data).
//   standing    stand up if sitting; wait for the scheduler to report standing
//   scanning    pan the head one full sweep (out to one side, across to the other, back to centre),
//               reversing on the measured gimbal angle
//   exploring   nobody in the sweep: drive to the nearest edge of unmapped space (needs the mapper),
//               then scan again there
//   approaching select the person, Camera/Spotlight so the head stays on them, and drive toward the
//               head's bearing until the robot's measured distance to them is `stopAt`
//   with        stopped beside them, head still tracking
// A lost target goes back to scanning.
const PAN = 0.5; // head pan stick while scanning
const SWEEP_DEG = 170; // gimbal angle (relative to the body) where the sweep reverses
const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));

export class Finder {
  constructor({ beni, nav, mapper, log, cap, stopAt }) {
    this.beni = beni;
    this.nav = nav;
    this.mapper = mapper;
    this.log = log;
    this.cap = cap;
    this.stopAt = stopAt; // metres
    this.phase = 'idle';
    this.note = '';
    this.want = null; // target id picked by a participant
    this.targetId = null;
    this.leg = 0; // sweep leg: 0 out right, 1 across to the left, 2 back to centre
    this.busy = false;
    setInterval(() => this.tick().catch((e) => { this.busy = false; this.log('find:', e.message); }), 100);
  }

  async start(want = null) {
    if (!this.beni.connected) return;
    this.want = want;
    if (this.phase !== 'idle') return; // already running: just the new choice
    this.note = '';
    this.nav.cancel();
    if (!this.beni.standing) {
      this.phase = 'standing';
      await this.beni.stand(true);
    } else {
      this.scan();
    }
    this.log('find: start', want != null ? `(person ${want})` : '');
  }

  scan() { this.phase = 'scanning'; this.leg = 0; this.note = ''; }

  async stop() {
    if (this.phase === 'idle') return;
    const id = this.targetId;
    this.phase = 'idle';
    this.note = '';
    this.targetId = this.want = null;
    this.nav.cancel();
    this.beni.drive(0, 0, 0);
    if (id != null) await this.beni.track(id, false).catch(() => {});
    await this.beni.halt();
    this.log('find: stopped');
  }

  // The person asked for, else the biggest box (the nearest one in the picture).
  pick() {
    const ts = this.beni.vision?.targets ?? [];
    if (!ts.length) return null;
    return ts.find((t) => t.id === this.want) ?? ts.reduce((a, t) => (t.width * t.height > a.width * a.height ? t : a));
  }

  async tick() {
    if (this.busy || this.phase === 'idle') return;
    const b = this.beni;
    if (!b.connected) { this.phase = 'idle'; this.note = 'lost the robot'; return; }

    if (this.phase === 'standing') {
      if (b.standing) this.scan();
      return;
    }

    if (this.phase === 'scanning' || this.phase === 'exploring') {
      const t = this.pick();
      if (t) return this.lockOn(t);
    }

    if (this.phase === 'scanning') {
      const g = b.summary().gimbalDeg ?? 0;
      if (this.leg === 0 && g >= SWEEP_DEG) this.leg = 1;
      if (this.leg === 1 && g <= -SWEEP_DEG) this.leg = 2;
      if (this.leg === 2 && g >= 0) {
        b.drive(0, 0, 0);
        return this.explore();
      }
      return b.drive(0, 0, PAN * (this.leg === 1 ? -1 : 1));
    }

    if (this.phase === 'exploring') {
      if (this.nav.phase === 'arrived' || this.nav.phase === 'blocked' || this.nav.phase === 'idle') this.scan();
      return;
    }

    const tr = b.tracking;
    if (tr?.status === 2 || tr?.status === 255) {
      this.log('find: person lost, scanning again');
      this.busy = true;
      try {
        b.drive(0, 0, 0);
        await b.track(this.targetId, false).catch(() => {});
        await b.mode(0);
      } finally { this.busy = false; }
      this.targetId = null;
      return this.scan();
    }
    const d = tr?.horizontal_dis > 0 && tr.horizontal_dis < 65535 ? tr.horizontal_dis / 100 : null;
    this.note = d != null ? `${d.toFixed(1)} m away` : '';

    if (this.phase === 'approaching') {
      if (d != null && d <= this.stopAt) {
        b.drive(0, 0, 0);
        this.phase = 'with';
        this.log('find: with the person');
        return;
      }
      // Spotlight keeps the head on the person, so the head angle is their bearing from the body.
      const g = b.gimbalRad; // + = person to the right
      const turn = clamp(1.5 * g, -1, 1) * this.cap;
      const obs = b.obstacleCm;
      const clear = obs == null || obs >= 50;
      const fwd = d != null && Math.abs(g) < 0.5 && clear ? this.cap * clamp((d - this.stopAt) / 0.6, 0.3, 1) : 0;
      if (!clear) this.note = 'something in the way';
      b.drive(fwd, turn);
      return;
    }

    if (this.phase === 'with' && d != null && d > this.stopAt + 0.5) this.phase = 'approaching'; // they walked off
  }

  async lockOn(t) {
    this.busy = true;
    try {
      this.nav.cancel();
      this.beni.drive(0, 0, 0);
      const ack = await this.beni.track(t.id, true);
      const result = ack.data?.ack?.result;
      if (result !== 0) throw new Error('tracking refused, result ' + result);
      await this.beni.mode(1); // Spotlight: head tracks, sticks still drive
      this.targetId = t.id;
      this.phase = 'approaching';
      this.log('find: approaching person', t.id);
    } finally { this.busy = false; }
  }

  async explore() {
    const pose = this.beni.pose;
    const path = pose ? await this.mapper.frontier(pose) : null;
    if (this.phase !== 'scanning') return; // stopped or locked on meanwhile
    if (!path) { this.note = this.mapper.up ? 'nowhere new to look' : 'nobody in view'; return this.scan(); }
    this.phase = 'exploring';
    this.note = 'looking somewhere new';
    this.nav.goTo(path, 'find');
  }
}
