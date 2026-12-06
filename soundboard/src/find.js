// Agent: gets Beni to a goal — a person, or a place such as "the kitchen".
//
// Who does what:
//   the mapper knows what the camera has looked at: in every picture, all the way to where the floor ends.
//   What is left is behind Beni, or hidden (round a corner, behind something). The mapper lists the spots
//   such space can be seen from; the nearest is next: turning to it where Beni stands, or the planner's
//   headings to it, followed by nav, and moving on the moment the map says it has been looked at;
//   Jev reads every camera picture: its levels slow or stop the drive (nav) and say which room is in view;
//   the robot's own detector finds people (device/data/tracking/target_data).
//
//   standing    stand up if sitting
//   recalling   a person was seen on an earlier errand (Jev remembers where): going there first
//   thinking    no one in sight: where is space not looked at yet?
//   exploring   on the way to the nearest spot it can be seen from
//   facing      there: turning the camera to it
//   going       place goal: driving to where Jev saw that place
//   approaching person goal: the person is selected, the head stays on them (Spotlight), the camera tilts up
//               to keep their head in the picture, and Beni follows the map's route to where they are until
//               the robot's measured distance to them is `stopAt`
//   with        stopped at that distance, head and camera still on them
const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));
const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));
const HEAD_AT = 0.15; // where the top of the person's box is held, as a fraction of the picture height from the top
const LOOK_GAIN = 0.15; // camera pitch change per 100 ms per picture-height of error
const ROOM_KEYS =['kitchen', 'living_room', 'bedroom', 'bathroom', 'dining_room', 'office', 'hallway'];

function bearingWords(rel) { // rel: radians, + = left
  const a = Math.abs(rel), side = rel > 0 ? 'left' : 'right';
  if (a < 0.4) return 'straight ahead';
  if (a < 1.2) return `ahead and to the ${side}`;
  if (a < 2.0) return `to the ${side}`;
  return `behind, on the ${side}`;
}

export class Finder {
  constructor({ beni, nav, mapper, brain, jev, log, say, cap, stopAt }) {
    Object.assign(this, { beni, nav, mapper, brain, jev, log, say, cap, stopAt });
    this.phase = 'idle';
    this.note = '';
    this.goal = null; // { kind: 'person', want } | { kind: 'place', name, key }
    this.targetId = null;
    this.pitch = 0; // camera pitch held while attending to a person, -1..1, + = up
    this.dead = []; // space still not looked at after turning to it, or with no way to where it can be seen from, this search
    this.way = null; // the planner's latest answer for the way to the person
    this.checked = null; // the picture count at the last check of the spot being driven to
    this.doing = null; // { point, look }: the spot being driven to, and the not-looked-at space to turn the camera to there
    this.busy = false;
    setInterval(() => this.tick().catch((e) => { this.busy = false; this.fail(e.message); }), 100);
  }

  // ---- goals ----
  async start(want = null) { return this.begin({ kind: 'person', want }); }

  async goPlace(name) {
    const plain = name.toLowerCase().replace(/^the\s+/, '').trim();
    const key = ROOM_KEYS.find((k) => k.replace('_', ' ') === plain) ?? name;
    this.jev.goalPlace = ROOM_KEYS.includes(key) ? null : name; // an extra Jev question for places outside its room list
    return this.begin({ kind: 'place', name, key });
  }

  async begin(goal) {
    if (!this.beni.connected) return;
    if (this.goal?.kind === 'person' && goal.kind === 'person' && this.phase !== 'idle') { this.goal = goal; return; } // just the new choice
    if (this.phase !== 'idle') await this.stop();
    this.goal = goal;
    this.note = '';
    this.dead = [];
    this.way = null;
    this.recalled = false; // whether this search has already been to where a person was last seen
    this.nav.cancel();
    this.since = await this.mapper.look(); // the search covers what the camera looks at from now on
    if (this.since == null) return this.fail('the mapper is not running');
    this.log('agent: goal', JSON.stringify(goal));
    if (!this.beni.standing) {
      this.phase = 'standing';
      await this.beni.stand(true);
    } else this.phase = 'thinking';
  }

  async stop() {
    if (this.phase === 'idle') return;
    const id = this.targetId;
    this.phase = 'idle';
    this.note = '';
    this.goal = this.targetId = this.doing = null;
    this.jev.goalPlace = null;
    this.nav.cancel();
    this.beni.drive(0, 0, 0);
    if (id != null) await this.beni.track(id, false).catch(() => {});
    await this.beni.halt();
    this.log('agent: stopped');
  }

  // Ends the goal and leaves the reason on screen.
  fail(why) {
    this.log('agent:', why);
    this.say(`Beni stopped: ${why}`);
    this.nav.cancel();
    this.phase = 'idle';
    this.goal = this.doing = null;
    this.jev.goalPlace = null;
    this.note = why;
  }

  // The person asked for, else the biggest box (the nearest one in the picture).
  pick() {
    const ts = this.beni.vision?.targets ?? [];
    if (!ts.length) return null;
    return ts.find((t) => t.id === this.goal.want) ?? ts.reduce((a, t) => (t.width * t.height > a.width * a.height ? t : a));
  }

  async tick() {
    if (this.busy || this.phase === 'idle') return;
    const b = this.beni, nav = this.nav;
    if (!b.connected) return this.fail('lost the robot');

    if (this.phase === 'standing') {
      if (b.standing) this.phase = 'thinking';
      return;
    }

    const looking = this.phase === 'thinking' || this.phase === 'exploring' || this.phase === 'facing' || this.phase === 'recalling';
    if (looking && this.goal.kind === 'person') {
      const t = this.pick();
      if (t) return this.lockOn(t);
    }
    if (looking && this.goal.kind === 'place') {
      const p = this.jev.places.get(this.goal.key);
      if (p) {
        this.phase = 'going';
        this.note = `${this.goal.name} is on the map`;
        this.say(`Beni is heading to ${this.goal.name}`);
        return nav.goTo(p, 'agent');
      }
    }

    if (this.phase === 'going') {
      if (nav.phase === 'arrived') { this.say(`Beni is at ${this.goal.name}`); this.phase = 'idle'; this.note = `at ${this.goal.name}`; this.goal = null; this.jev.goalPlace = null; }
      else if (nav.phase === 'blocked') this.fail(`something is in the way to ${this.goal.name}`);
      else if (nav.phase === 'idle') this.fail('the drive was interrupted');
      return;
    }

    // On the way to the spot, or there and turning the camera to the space not looked at. The moment the map
    // says that space has been looked at (often on the way), on to the next. Still not looked at after
    // turning to it, or no way there: not picked again.
    if (this.phase === 'exploring' || this.phase === 'facing') {
      const p = this.doing.point;
      if (!nav.active) {
        if (this.phase === 'exploring' && nav.phase === 'arrived') {
          if (!b.camPose) return; // no pose for now: wait for it
          this.phase = 'facing';
          return nav.face(Math.atan2(this.doing.look.y - b.camPose.y, this.doing.look.x - b.camPose.x), 'agent');
        }
        this.dead.push(this.doing.look);
        this.phase = 'thinking';
        return;
      }
      if (this.mapper.map?.frames === this.checked) return; // no new picture since the last check
      this.checked = this.mapper.map?.frames;
      this.busy = true;
      try {
        const fr = await this.mapper.frontiers(b.pose);
        if (!fr || !this.doing || (this.phase !== 'exploring' && this.phase !== 'facing')) return;
        const d = this.doing, near = (ax, ay, q) => Math.hypot(ax - q.x, ay - q.y) < 0.5;
        // Turning where Beni stands: done when that space is off the list. On the way somewhere: Beni stays on
        // its way while the list still has that spot or that space, and when it has neither goes on to the
        // next spot to drive to (turning to what is in sight waits until Beni is standing there).
        if (!d.far) { if (!fr.some((f) => near(f.lx, f.ly, d.look))) this.phase = 'thinking'; return; }
        const drives = fr.filter((f) => f.dist > 0);
        if (drives.some((f) => near(f.lx, f.ly, d.look) || near(f.x, f.y, d.point))) return;
        if (drives.some((f) => !this.dead.some((p) => near(f.lx, f.ly, p)))) this.decide(drives);
        else { nav.cancel(); this.phase = 'thinking'; }
      } finally { this.busy = false; }
      return;
    }

    // A person was seen on an earlier errand: Beni goes to where they stood before it looks anywhere else.
    // Not there any more (Beni arrives, or cannot get there, and the detector has shown no one): forgotten,
    // and the search goes on from where Beni is.
    if (this.phase === 'recalling') {
      if (nav.active) return;
      this.jev.places.delete('person');
      this.say('No one where Beni last saw a person; looking around');
      this.phase = 'thinking';
      return;
    }

    if (this.phase === 'thinking') {
      const seen = this.goal.kind === 'person' && !this.recalled && this.jev.places.get('person');
      if (seen) {
        this.recalled = true;
        this.phase = 'recalling';
        this.note = 'going to where a person was last seen';
        this.say(`Beni remembers a person ${Math.hypot(seen.x - b.pose.x, seen.y - b.pose.y).toFixed(1)} m away and is going there`);
        this.log(`agent: a person was last seen at (${seen.x.toFixed(2)}, ${seen.y.toFixed(2)})`);
        return nav.goTo(seen, 'agent');
      }
      if (!(this.mapper.map?.frames > this.since)) return; // no picture since the search began yet
      this.busy = true;
      try {
        const fr = await this.mapper.frontiers(b.pose);
        if (!fr) return this.fail('the mapper is not running');
        if (this.phase === 'thinking') this.decide(fr);
      } finally { this.busy = false; }
      return;
    }

    // ---- person: approaching / with ----
    const tr = b.tracking;
    if (tr?.status === 2 || tr?.status === 255) {
      this.log('agent: person lost, looking again');
      this.busy = true;
      try {
        b.drive(0, 0, 0);
        await b.track(this.targetId, false).catch(() => {});
        await b.mode(0);
      } finally { this.busy = false; }
      this.targetId = null;
      this.phase = 'thinking';
      return;
    }
    const d = tr?.horizontal_dis > 0 && tr.horizontal_dis < 65535 ? tr.horizontal_dis / 100 : null;
    this.note = d != null ? `${d.toFixed(1)} m away` : '';

    // Attention: tilt the camera so the person's head, not their feet, is in the picture. The top of their
    // box (from the robot's detector) is held at HEAD_AT of the way down the picture.
    const box = b.targets.find((t) => t.id === this.targetId);
    if (box) this.pitch = clamp(this.pitch + LOOK_GAIN * (HEAD_AT - (box.y - box.h / 2)), -1, 1);

    // One controller for approaching and for staying with them: Beni keeps `stopAt` metres from the person,
    // driving forward when farther and backing away when nearer. It never stops being commanded, so Beni
    // cannot creep or turn on its own while it waits.
    // Spotlight keeps the head on the person, so the head angle is their bearing from the body, and with the
    // measured distance that is where they are on the map. Approaching, the body follows the map's route to
    // that spot (round whatever is between), as nav does; at `stopAt` it faces them.
    const g = b.gimbalRad; // + = person to the right
    const pose = b.pose;
    const now = performance.now();
    if (d != null && pose && now - (this.asked ?? 0) > 300) {
      this.asked = now;
      const at = { x: pose.x + d * Math.cos(pose.yaw - g), y: pose.y + d * Math.sin(pose.yaw - g) };
      this.mapper.heading(pose, at).then((r) => { this.way = r; });
    }
    let fwd = 0, turn = clamp(1.5 * g, -1, 1) * this.cap;
    if (this.phase === 'with') {
      if (d != null && Math.abs(g) < 0.5) fwd = this.cap * clamp((d - this.stopAt) / 0.6, -1, 1);
    } else if (this.way && pose && d != null) {
      const err = wrap(this.way.heading - pose.yaw);
      turn = clamp(-1.5 * err, -1, 1) * this.cap; // stick + = right = yaw decreasing
      if (Math.abs(err) < 0.5) fwd = this.cap * clamp((d - this.stopAt) / 0.6, 0, 1);
    }
    const obs = b.obstacleCm;
    if (fwd > 0 && obs != null && obs < 50) { fwd = 0; this.note = 'something in the way'; }
    b.drive(fwd, turn, 0, this.pitch);

    if (this.phase === 'approaching' && d != null && d <= this.stopAt + 0.1) {
      this.phase = 'with';
      this.say('Beni is with the person');
    } else if (this.phase === 'with' && d != null && d > this.stopAt + 0.5) this.phase = 'approaching'; // they walked off
  }

  // No one in the pictures so far. Is there space the camera has not looked at, beside floor Beni can get to?
  // The mapper lists the spots such space can be seen from, nearest first: the nearest is next (when it is
  // where Beni stands, that is just turning to it). None: everywhere Beni can get to has been looked at.
  decide(all) {
    const pose = this.beni.pose;
    const fr = all.filter((f) => !this.dead.some((p) => Math.hypot(f.lx - p.x, f.ly - p.y) < 0.5));
    if (!fr.length) return this.fail(`looked everywhere Beni can get to: ${this.goal.kind === 'person' ? 'no one' : `${this.goal.name} was not seen${this.jev.status === 'no key' ? ' (Jev, which reads the pictures for it, has no key)' : ''}`}`);
    const f = fr.find((c) => c.dist > 0) ?? fr[0]; // somewhere to drive to see hidden space comes first: the camera looks around as Beni drives; turning where it stands is for when nothing is hidden
    this.doing = { point: { x: f.x, y: f.y }, look: { x: f.lx, y: f.ly }, far: f.dist > 0 };
    this.note = `looking ${bearingWords(wrap(Math.atan2(f.ly - pose.y, f.lx - pose.x) - pose.yaw))}, ${f.dist.toFixed(1)} m away`;
    this.phase = 'exploring';
    this.checked = this.mapper.map?.frames;
    this.nav.goTo(f, 'agent');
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
      this.pitch = 0;
      this.phase = 'approaching';
      this.say('Beni sees a person and is going to them');
    } finally { this.busy = false; }
  }
}
