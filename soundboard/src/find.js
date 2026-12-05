// Agent: gets Beni to a goal — a person, or a place such as "the kitchen".
//
// Who does what:
//   the local model (brain) picks where to look next, from options this file lays out, reading Jev's levels;
//   the mapper's planner turns the pick into headings, and nav follows them, replanning as the map grows;
//   Jev reads every camera picture: its levels slow or stop the drive (nav) and say which room is in view;
//   the robot's own detector finds people (device/data/tracking/target_data).
//
//   standing    stand up if sitting
//   thinking    the local model is choosing among: each reachable edge of unmapped space, a turn, giving up
//   exploring   driving to the chosen edge; the map and the options change on the way
//   turning     turning the body to look another way
//   going       place goal: driving to where Jev saw that place
//   approaching person goal: the person is selected, the head stays on them (Spotlight), the camera tilts up
//               to keep their head in the picture, and Beni drives toward the head's bearing until the
//               robot's measured distance to them is `stopAt`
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
    this.history = []; // what was tried and how it went, for the local model
    this.doing = null; // the option being carried out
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
    this.history = [];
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

    const looking = this.phase === 'thinking' || this.phase === 'exploring' || this.phase === 'turning';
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

    if (this.phase === 'exploring' || this.phase === 'turning') {
      if (nav.active) return;
      this.history.push(`${this.doing.text} -> ${nav.phase === 'arrived' ? 'done, goal not in view yet' : nav.phase === 'blocked' ? 'blocked by something' : 'interrupted'}`);
      if (this.history.length > 6) this.history.shift();
      this.phase = 'thinking';
      return;
    }

    if (this.phase === 'thinking') {
      if (!(this.mapper.map?.frames > this.since)) return; // no picture since the search began yet
      return this.decide();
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

    // One controller for approaching and for staying with them: the body keeps facing the person and keeps
    // `stopAt` metres from them, driving forward when farther and backing away when nearer. It never stops
    // being commanded, so Beni cannot creep or turn on its own while it waits.
    // Spotlight keeps the head on the person, so the head angle is their bearing from the body.
    const g = b.gimbalRad; // + = person to the right
    const turn = clamp(1.5 * g, -1, 1) * this.cap;
    const obs = b.obstacleCm;
    const clear = obs == null || obs >= 50;
    let fwd = d != null && Math.abs(g) < 0.5 ? this.cap * clamp((d - this.stopAt) / 0.6, -1, 1) : 0;
    if (fwd > 0 && !clear) { fwd = 0; this.note = 'something in the way'; }
    b.drive(fwd, turn, 0, this.pitch);

    if (this.phase === 'approaching' && d != null && d <= this.stopAt + 0.1) {
      this.phase = 'with';
      this.say('Beni is with the person');
    } else if (this.phase === 'with' && d != null && d > this.stopAt + 0.5) this.phase = 'approaching'; // they walked off
  }

  // Lay out the options, let the local model pick, act on the pick.
  async decide() {
    this.busy = true;
    try {
      const pose = this.beni.pose;
      if (!this.brain.up) return this.fail('the local model is not running');
      const fr = await this.mapper.frontiers(pose);
      if (!fr) return this.fail('the mapper is not running');
      if (!fr.length) return this.fail('looked everywhere Beni can get to'); // nothing left that a turn or a drive would show
      const options = fr.slice(0, 6).map((f) => ({
        key: `explore_${f.id}`, point: { x: f.x, y: f.y },
        text: `unexplored opening ${f.dist.toFixed(1)} m away, ${bearingWords(wrap(Math.atan2(f.y - pose.y, f.x - pose.x) - pose.yaw))}, ${f.width.toFixed(1)} m wide`,
      }));
      options.push(
        { key: 'turn_left', turn: Math.PI / 2, text: 'turn to face left and look there' },
        { key: 'turn_right', turn: -Math.PI / 2, text: 'turn to face right and look there' },
        { key: 'turn_around', turn: Math.PI, text: 'turn around and look behind' },
        { key: 'give_up', text: 'stop: there is nowhere left to look' },
      );
      this.note = 'thinking…';
      const goal = this.goal.kind === 'person' ? 'find a person' : `reach ${this.goal.name}`;
      const ans = await this.brain.decide({
        goal, sees: this.jev.describe(), places: [...this.jev.places.keys()].map((k) => k.replace('_', ' ')),
        history: this.history, options: options.map(({ key, text }) => ({ key, text })),
      });
      if (this.phase !== 'thinking') return; // stopped, or the goal came into view meanwhile
      const o = options.find((x) => x.key === ans.choice);
      this.doing = o;
      this.note = ans.why;
      this.say(`Beni chose: ${o.text}${ans.why ? ` (${ans.why})` : ''}`);
      if (o.key === 'give_up') return this.fail('nowhere left to look');
      if (o.point) { this.phase = 'exploring'; this.nav.goTo(o.point, 'agent'); }
      else { this.phase = 'turning'; this.nav.face(wrap(this.beni.camPose.yaw + o.turn), 'agent'); }
    } finally { this.busy = false; }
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
