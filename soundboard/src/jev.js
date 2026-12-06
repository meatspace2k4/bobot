// Jev (TypeSafe System One): fast reads of the camera picture, one request per picture.
//
// Jev makes the judgments ("how close is the thing ahead", "which room is this"); the code below decides
// what to do with them. All question wording and every threshold is in this file.
//   reads   -> reflex(): slow / stop / veer while driving (nav.js applies it), and what the thing ahead is,
//              for the warning
//   room    -> places: where each kind of room was seen on the map (agent.js drives to them)
//   person  -> shown to the local model along with the other levels
//
// The picture goes to api.typesafe.ai. Without TYPESAFE_API_KEY nothing is sent and status says so.
import { randomUUID } from 'node:crypto';

const API = 'https://api.typesafe.ai/v1/systemone';
const MODEL = 'jev-1.14.0';
const STALE_MS = 2500; // a read older than this no longer describes what is in front of Beni

const CLEAR_LEVELS = (where) => [
  `Bare floor runs far into the distance ${where}.`,
  `The floor ${where} is bare for a few robot lengths, then there is furniture or a wall.`,
  `Furniture, a wall or another object stands on the floor about one robot length away ${where}.`,
  `A furniture leg, a wall or another object is right in front of the camera ${where}, filling that part of the picture.`,
];

const ROOMS = {
  kitchen: 'A kitchen: counters, cupboards, a cooker, a sink or a fridge.',
  living_room: 'A living room: a sofa, armchairs, a television or a coffee table.',
  bedroom: 'A bedroom: a bed, a wardrobe or bedside tables.',
  bathroom: 'A bathroom: a toilet, a bath, a shower or a washbasin.',
  dining_room: 'A dining room: a dining table with chairs around it.',
  office: 'An office or study: a desk, a computer or an office chair.',
  hallway: 'A hallway, corridor or entrance: a narrow passage with doors, coats or shoes.',
};

// What the thing ahead is: the options Jev picks from, and the words the warning uses for each.
const AHEAD = {
  wall: ['A wall, a partition or a closed door.', 'a wall'],
  person: ['A person: legs, feet or shoes being worn.', 'a person'],
  seating: ['A sofa, an armchair or a chair.', 'a chair or sofa'],
  table: ['A table or a desk, or one of its legs.', 'a table'],
  cabinet: ['A cupboard, a kitchen unit, a shelf, a chest of drawers or a wardrobe.', 'a cupboard'],
  appliance: ['A fridge, an oven, a washing machine or another appliance.', 'an appliance'],
  box: ['A box, a bag, a bin or a basket.', 'a box or bin'],
  small_object: ['A cable, a shoe, a toy or another small loose object.', 'a small object'],
  pet: ['A cat, a dog or another animal.', 'a pet'],
};

function questions(goalPlace) {
  const q = {
    path_ahead: {
      type: 'score',
      instructions: 'How close is the nearest thing standing on the floor in the middle third of `camera`?',
      criteria: CLEAR_LEVELS('in the middle of the picture'),
    },
    open_left: {
      type: 'score',
      instructions: 'How close is the nearest thing standing on the floor in the left third of `camera`?',
      criteria: CLEAR_LEVELS('on the left of the picture'),
    },
    open_right: {
      type: 'score',
      instructions: 'How close is the nearest thing standing on the floor in the right third of `camera`?',
      criteria: CLEAR_LEVELS('on the right of the picture'),
    },
    thing_ahead: {
      type: 'choice',
      instructions: 'What is the nearest thing standing on the floor in the middle third of `camera`?',
      criteria: Object.fromEntries(Object.entries(AHEAD).map(([k, v]) => [k, v[0]])),
    },
    thing_in_path: {
      type: 'noul',
      instructions: 'Is a furniture leg, cable, shoe or other small object standing or lying on the floor in the lower middle of `camera`?',
      criteria: { true: 'A leg, cable, shoe, toy or similar object is on the floor in the lower middle of the picture.', false: 'The floor in the lower middle of the picture is bare.' },
    },
    person_visible: {
      type: 'noul',
      instructions: 'Is a person, or part of a person such as legs or feet, visible in `camera`?',
    },
    person_where: { type: 'box', instructions: 'Where is the person in `camera`?' },
    room: { type: 'choice', instructions: 'What kind of room is `camera` taken in?', criteria: ROOMS },
    room_fits: {
      type: 'noul',
      instructions: 'Does `camera` show enough furniture or fittings to tell what kind of room it was taken in?',
      criteria: { true: 'Furniture or fittings typical of one kind of room are visible.', false: 'Only bare floor, walls or unrecognisable objects are visible.' },
    },
  };
  q.room_where = { type: 'box', instructions: 'Where in `camera` are the furniture or fittings that show what kind of room it is taken in?' };
  if (goalPlace) {
    q.at_goal = { type: 'noul', instructions: `Does \`camera\` show ${goalPlace}?` };
    q.goal_where = { type: 'box', instructions: `Where is ${goalPlace} in \`camera\`?` };
  }
  return q;
}

export class Jev {
  constructor({ key, url, locate, log, say }) {
    this.key = key || null;
    this.locate = locate; // (camera pose, box in the picture) -> { x, y } on the map in front of the nearest thing in it, or null
    this.url = url || API; // ./start.sh sim points this at the sim, which answers from what its camera faces
    this.log = log;
    this.say = say;
    this.status = this.key ? 'starting' : 'no key'; // no key | starting | ok | error: ...
    this.reads = null; // { at, ms, pose, path, left, right, thing, person, room, roomP, roomFits, atGoal }
    // What Beni remembers from one command to the next. room name -> { x, y, p }: where on the map that room was
    // when it was seen most surely; 'person' -> where a person stood the last time one was seen.
    this.places = new Map();
    this.goalPlace = null; // free-text place the agent is looking for, e.g. "the kitchen"
    this.busy = false;
    this.lastRequest = null; // the last payload sent, without the picture, for inspection
  }

  // Called with every camera picture; one request is in flight at a time, so pictures in between are skipped.
  async see(jpeg, pose, cam) {
    if (!this.key || this.busy || !pose || !cam) return;
    this.busy = true;
    const ref = randomUUID();
    const goal = this.goalPlace;
    const body = {
      model: MODEL,
      state: { camera: ref, about: 'camera is the forward view from a wheeled robot about 20 cm tall, with its lens close to the floor.' },
      questions: questions(goal),
      assets: { [ref]: { type: 'image', format: 'jpg', data_base64: jpeg.toString('base64') } },
    };
    this.lastRequest = { model: body.model, state: body.state, questions: body.questions };
    const t0 = performance.now();
    try {
      const r = await fetch(this.url, {
        method: 'POST',
        headers: { Authorization: `Bearer ${this.key}`, 'Content-Type': 'application/json', 'TypeSafe-Danger-Zone-Images': 'true' },
        body: JSON.stringify(body),
        signal: AbortSignal.timeout(8000),
      });
      const text = await r.text();
      if (!r.ok) throw new Error(`HTTP ${r.status} ${text.slice(0, 200)}`);
      const a = JSON.parse(text).answers;
      this.reads = {
        at: performance.now(), ms: Math.round(performance.now() - t0), pose, cam,
        path: a.path_ahead.score, left: a.open_left.score, right: a.open_right.score,
        thing: a.thing_in_path.noul, person: a.person_visible.noul,
        what: a.thing_ahead.choice, whatP: a.thing_ahead.probabilities[a.thing_ahead.choice],
        room: a.room.choice, roomP: a.room.probabilities[a.room.choice], roomFits: a.room_fits.noul,
        atGoal: goal ? a.at_goal.noul : null, goal,
        roomBox: a.room_where.box, goalBox: goal ? a.goal_where.box : null, personBox: a.person_where.box,
      };
      await this.remember(this.reads);
      this.setStatus('ok');
    } catch (e) {
      this.reads = null; // a failed call is not an answer
      this.setStatus('error: ' + e.message);
      await new Promise((res) => setTimeout(res, 2000));
    }
    this.busy = false;
  }

  setStatus(s) {
    if (s !== this.status) { this.status = s; this.log('jev:', s); if (s.startsWith('error')) this.say?.(`Jev ${s}`); }
  }

  // Where rooms are: for each kind of room, where it was when Jev was surest it was looking at one. Jev says
  // where in the picture it is (a box); the mapper says where the nearest thing in that part of the view
  // stands: the floor in front of it.
  async remember(r) {
    if (r.roomFits > 0.7 && r.roomP > 0.7) await this.place(r.room, r.roomP * r.roomFits, r.roomBox, `the ${r.room.replace('_', ' ')}`, r.cam);
    if (r.goal && r.atGoal > 0.7) await this.place(r.goal, r.atGoal, r.goalBox, r.goal, r.cam);
    // A person seen on any errand is remembered too, where they stood the last time they were seen (people
    // move, rooms do not): the next search for a person starts there.
    if (r.person > 0.7) await this.place('person', r.person, r.personBox, 'a person', r.cam, true);
  }

  async place(key, p, box, words, cam, latest = false) {
    const old = this.places.get(key);
    if (old && p < old.p && !latest) return;
    const at = await this.locate(cam, box);
    if (!at) return; // the map has nothing standing along that line of sight yet: it cannot be placed from here
    if (!old) { this.say?.(`Beni found ${words}`); this.log(`jev: ${key} is at (${at.x.toFixed(2)}, ${at.y.toFixed(2)})`); }
    this.places.set(key, { x: at.x, y: at.y, p });
  }

  get fresh() { return this.reads && performance.now() - this.reads.at < STALE_MS ? this.reads : null; }

  // The decision table for driving. Scores run 0 (open floor far ahead) .. 3 (object right in front).
  //   path >= 2.5                       stop; turn toward the side with more floor
  //   path >= 1.5, or thing_in_path yes  slow to 40 %; lean toward the side with more floor
  //   otherwise                          full speed, no change
  // "More floor" needs the two sides to differ by half a level; closer than that, no lean.
  reflex() {
    const r = this.fresh;
    if (!r) return null;
    const veer = Math.abs(r.left - r.right) < 0.5 ? 0 : r.left < r.right ? -1 : 1; // + = right
    // what it is: Jev's pick when it is more likely than not, else just "something"
    const what = r.whatP > 0.5 ? AHEAD[r.what][1] : 'something';
    if (r.path >= 2.5) return { speed: 0, veer, why: `Jev: ${what} right in front` };
    if (r.path >= 1.5) return { speed: 0.4, veer, why: `Jev: ${what} close ahead` };
    if (r.thing > 0.7) return { speed: 0.4, veer, why: 'Jev: object on the floor ahead' };
    return { speed: 1, veer: 0, why: '' };
  }

  // What the local model is shown: the levels as words.
  describe() {
    const r = this.fresh;
    if (!r) return null;
    const level = (s) => ['open floor far ahead', 'clear for a few robot lengths', 'object about one robot length away', 'object right in front'][Math.round(s)];
    return {
      ahead: level(r.path), left: level(r.left), right: level(r.right),
      nearest_thing_ahead: r.whatP > 0.5 ? AHEAD[r.what][1] : 'cannot tell',
      object_on_floor_ahead: r.thing > 0.7 ? 'yes' : r.thing < 0.3 ? 'no' : 'unsure',
      person_in_view: r.person > 0.7 ? 'yes' : r.person < 0.3 ? 'no' : 'unsure',
      room: r.roomFits > 0.7 && r.roomP > 0.7 ? r.room.replace('_', ' ') : 'cannot tell',
    };
  }

  summary() {
    const r = this.fresh;
    return {
      status: this.status,
      reads: r ? { path: r.path, left: r.left, right: r.right, thing: r.thing, person: r.person, what: r.what, whatP: r.whatP, room: r.room, roomP: r.roomP, roomFits: r.roomFits, ms: r.ms,
        personBox: r.personBox, roomBox: r.roomBox, goalBox: r.goalBox, goal: r.goal ?? null, atGoal: r.atGoal } : null,
      places: [...this.places].map(([name, p]) => ({ name, x: p.x, y: p.y })),
    };
  }
}
