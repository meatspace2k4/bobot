// Beni Soundboard: Discord Activity backend + voice bot + link to the robot.
import http from 'node:http';
import { readFile } from 'node:fs/promises';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { WebSocketServer } from 'ws';
import { Mixer } from './mixer.js';
import { Sounds } from './sounds.js';
import { DiscordSide } from './discord.js';
import { Beni } from './beni.js';
import { Nav, pixelRay, CAMERA } from './nav.js';
import { Mapper } from './mapper.js';
import { Finder } from './find.js';
import { Brain } from './brain.js';
import { Jev } from './jev.js';

const ROOT = path.dirname(path.dirname(fileURLToPath(import.meta.url)));
try { process.loadEnvFile(path.join(ROOT, '.env')); } catch { /* no .env: environment only */ }
const env = process.env;
const PORT = Number(env.PORT ?? 8811);
const DEV = env.DEV === '1'; // local testing without Discord: localhost clients skip sign-in
const DRIVE_CAP = Number(env.DRIVE_CAP ?? 0.5); // fraction of full stick for anything this server drives
const APPROACH_DIST = Number(env.APPROACH_DIST ?? 1.8); // metres from a person where Beni stops (the firmware's own Follow distance)
const UPLOAD_MAX_BYTES = 5 << 20;
const UPLOAD_MAX_SECONDS = 20;
const log = (...a) => console.log(new Date().toISOString().slice(11, 19), ...a);

const mixer = new Mixer();
const sounds = new Sounds(path.join(ROOT, 'sounds'));
const beni = new Beni({ url: env.BENI_DAEMON ?? 'http://127.0.0.1:8767', log });
const mapper = new Mapper({ url: env.MAPPER ?? 'http://127.0.0.1:8812', log });
const brain = new Brain({ url: env.BRAIN ?? 'http://127.0.0.1:8813', log });
const jev = new Jev({ key: env.JEV_URL ? 'sim' : env.TYPESAFE_API_KEY, url: env.JEV_URL, locate: (cam, box) => { const yaw = (x) => cam.yaw - Math.atan((x - 0.5) * 2 * Math.tan(CAMERA.hfovDeg * Math.PI / 360)); return mapper.end(cam, yaw(box.left), yaw(box.right)); }, log, say: (t) => say(t) });
const nav = new Nav({ beni, mapper, log, cap: DRIVE_CAP });
nav.reflex = () => jev.reflex();
const finder = new Finder({ beni, nav, mapper, brain, jev, log, say: (t) => say(t), cap: DRIVE_CAP, stopAt: APPROACH_DIST });
const discord = env.DISCORD_BOT_TOKEN ? new DiscordSide({ token: env.DISCORD_BOT_TOKEN, mixer, sounds, log }) : null;

mixer.onRobot = (frame) => beni.audio(frame);

const clients = new Set();
const feed = []; // last things people did: [{ at, text }]
const say = (text) => { feed.push({ at: Date.now(), text }); if (feed.length > 8) feed.shift(); log(text); };
let frame = null; // latest camera picture and where the camera was: { jpeg, seq, pose }

const isLocal = (req) => ['127.0.0.1', '::1', '::ffff:127.0.0.1'].includes(req.socket.remoteAddress) && !req.headers['cf-connecting-ip'] && !req.headers['x-forwarded-for'];

// ---- HTTP: static Activity files + OAuth code exchange -------------------------------------------
const TYPES = { '.html': 'text/html; charset=utf-8', '.js': 'text/javascript', '.css': 'text/css' };
const server = http.createServer(async (req, res) => {
  const url = new URL(req.url, 'http://x');
  try {
    if (url.pathname === '/api/config') return json(res, { clientId: env.DISCORD_CLIENT_ID ?? null, dev: DEV });
    if (url.pathname === '/api/token' && req.method === 'POST') {
      const { code } = JSON.parse(await body(req));
      const r = await fetch('https://discord.com/api/oauth2/token', {
        method: 'POST',
        headers: { 'Content-Type': 'application/x-www-form-urlencoded' },
        body: new URLSearchParams({ client_id: env.DISCORD_CLIENT_ID, client_secret: env.DISCORD_CLIENT_SECRET, grant_type: 'authorization_code', code }),
      });
      if (!r.ok) return json(res, { error: 'token exchange failed' }, 401);
      return json(res, { access_token: (await r.json()).access_token });
    }
    // For the mapper sidecar on this machine: the latest picture and the camera pose it was taken from.
    if (url.pathname === '/internal/frame') {
      if (!isLocal(req)) return res.writeHead(403).end();
      if (!frame?.pose) return res.writeHead(204).end();
      res.writeHead(200, { 'Content-Type': 'image/jpeg', 'X-Pose': JSON.stringify(frame.pose), 'X-Seq': String(frame.seq) });
      return res.end(frame.jpeg);
    }
    const rel = url.pathname === '/' ? 'index.html' : url.pathname.slice(1);
    const file = path.join(ROOT, 'web', path.normalize(rel));
    if (!file.startsWith(path.join(ROOT, 'web') + path.sep)) throw new Error('outside web/');
    const data = await readFile(file);
    res.writeHead(200, { 'Content-Type': TYPES[path.extname(file)] ?? 'application/octet-stream', 'Cache-Control': 'no-store' });
    res.end(data);
  } catch {
    res.writeHead(404).end('not found');
  }
});
const json = (res, obj, code = 200) => { res.writeHead(code, { 'Content-Type': 'application/json', 'Cache-Control': 'no-store' }); res.end(JSON.stringify(obj)); };
const body = (req) => new Promise((ok, bad) => { let s = ''; req.on('data', (d) => { s += d; if (s.length > 1e5) req.destroy(); }); req.on('end', () => ok(s)); req.on('error', bad); });

// ---- taps on the picture ---------------------------------------------------------------------------
// On a person's box: go to that person. On the floor: drive to that spot. Above the horizon: face it.
async function tap(x, y, user) {
  if (!beni.connected) return;
  const hit = beni.targets.find((t) => Math.abs(x - t.x) <= t.w / 2 && Math.abs(y - t.y) <= t.h / 2);
  if (hit) {
    say(`${user.name} sent Beni to a person`);
    return finder.start(hit.id);
  }
  if (finder.phase !== 'idle') await finder.stop();
  if (!beni.standing) return say(`${user.name} tapped, but Beni is sitting`);
  const geo = nav.pixelToFloor(x, y);
  if (!geo) return;
  const seen = await mapper.point(x, y); // from the depth map when the mapper is running
  const point = seen ?? geo.point;
  if (!point) {
    nav.face(geo.heading, user.name);
    return say(`${user.name} turned Beni`);
  }
  nav.goTo(point, user.name);
  say(`${user.name} sent Beni to a spot ${Math.hypot(point.x - beni.pose.x, point.y - beni.pose.y).toFixed(1)} m away`);
}

// A typed command ("go to the kitchen"): the local model says what it asks for, the agent carries it out.
async function command(text, user) {
  say(`${user.name}: “${text}”`);
  if (!brain.up) return say('Beni cannot take commands: the local model is not running');
  let c;
  try { c = await brain.command(text, [...jev.places.keys()].map((k) => k.replace('_', ' '))); } catch (e) { return say(`Beni did not understand: ${e.message}`); }
  log('command ->', JSON.stringify(c));
  switch (c.intent) {
    // A person is found by the robot's own detector; anything else by Jev reading the pictures for it.
    case 'seek':
      if (c.person) return finder.start();
      say(`Beni is looking for ${c.goal}`);
      return finder.goPlace(c.goal);
    case 'stand': return beni.stand(true);
    case 'sit': await finder.stop(); nav.cancel(); return beni.stand(false);
    case 'stop': nav.cancel(); await finder.stop(); return beni.halt();
    default: return say('Beni has nothing to do for that');
  }
}

// ---- WebSocket: one per Activity participant ------------------------------------------------------
const wss = new WebSocketServer({ server, path: '/ws', maxPayload: UPLOAD_MAX_BYTES + 1024 });
wss.on('connection', (ws, req) => {
  const local = isLocal(req);
  let user = null;
  let upload = null; // { name } announced, waiting for the bytes
  const fail = (message) => { ws.send(JSON.stringify({ type: 'error', message })); ws.close(); };
  const tell = (message) => ws.send(JSON.stringify({ type: 'toast', message }));

  ws.on('message', async (raw, isBinary) => {
    if (isBinary) {
      if (!user || !upload) return;
      const { name } = upload;
      upload = null;
      try {
        const id = await sounds.addUpload(name, raw, UPLOAD_MAX_SECONDS);
        say(`${user.name} added the sound “${sounds.items.get(id).name}”`);
      } catch (e) { tell(`Could not add that sound. ${e.message}`); }
      return;
    }
    let m;
    try { m = JSON.parse(raw); } catch { return; }
    try {
      if (!user) {
        if (m.type !== 'hello') return;
        if (m.dev) {
          if (!(DEV && local)) return fail('Sign-in required.');
          user = { id: 'dev', name: 'dev' };
        } else {
          if (!discord) return fail('The Discord bot is not configured on the server.');
          const r = await fetch('https://discord.com/api/users/@me', { headers: { Authorization: `Bearer ${m.token}` } });
          if (!r.ok) return fail('Discord sign-in was not accepted.');
          const u = await r.json();
          if (!(await discord.inChannel(m.guildId, m.channelId, u.id))) return fail('Join the voice channel to use this.');
          await discord.join(m.guildId, m.channelId);
          user = { id: u.id, name: u.global_name ?? u.username };
        }
        ws.user = user;
        clients.add(ws);
        log('participant +', user.name);
        beni.openCall(); // speaker call is held open while anyone is in the Activity
        ws.send(JSON.stringify({ type: 'ready', you: user.id }));
        ws.send(JSON.stringify({ type: 'sounds', sounds: sounds.list() }));
        if (mapper.map) ws.send(JSON.stringify({ type: 'grid', ...mapper.map }));
        return;
      }
      const unit = (v, hi) => Math.min(hi, Math.max(0, Number(v) || 0));
      switch (m.type) {
        case 'play':
          mixer.playClip(await sounds.pcm(m.id), true);
          say(`${user.name} played ${sounds.items.get(m.id)?.name ?? 'a sound'}`);
          break;
        case 'tap': await tap(unit(m.x, 1), unit(m.y, 1), user); break;
        case 'goto': { // a tap on the map: a world point
          if (!beni.connected || !beni.standing) { say(`${user.name} tapped the map, but Beni is sitting`); break; }
          if (finder.phase !== 'idle') await finder.stop();
          const p = { x: Number(m.x), y: Number(m.y) };
          if (!Number.isFinite(p.x) || !Number.isFinite(p.y)) break;
          nav.goTo(p, user.name);
          say(`${user.name} sent Beni to a spot on the map`);
          break;
        }
        case 'find': say(`${user.name} asked Beni to find a person`); await finder.start(); break;
        case 'findStop': await finder.stop(); break;
        case 'command': await command(String(m.text).slice(0, 200), user); break;
        case 'stand': await beni.stand(!!m.up); say(`${user.name} told Beni to ${m.up ? 'stand' : 'sit'}`); break;
        case 'stop':
          nav.cancel();
          mixer.stopClips();
          await finder.stop();
          await beni.halt();
          say(`${user.name} pressed Stop`);
          break;
        case 'gesture': await beni.gesture(String(m.kind)); say(`${user.name} made Beni ${String(m.kind).replace('_', ' ')}`); break;
        case 'sfx': await beni.sfx(m.id ? 1 : 0); say(`${user.name} made Beni ${m.id ? 'chirp' : 'bark'}`); break;
        case 'vol': mixer.gain.set(String(m.user), unit(m.gain, 2)); break;
        case 'mute': m.muted ? mixer.muted.add(String(m.user)) : mixer.muted.delete(String(m.user)); break;
        case 'master': mixer.master = unit(m.gain, 2); break;
        case 'clipvol': mixer.clipGain = unit(m.gain, 2); break;
        case 'upload':
          if (Number(m.size) > UPLOAD_MAX_BYTES) { tell('That file is over 5 MB.'); break; }
          upload = { name: String(m.name) };
          break;
      }
    } catch (e) {
      log('ws message failed:', m.type, e.message);
      tell(e.message);
    }
  });
  ws.on('close', () => {
    if (!user) return;
    clients.delete(ws);
    log('participant -', user.name);
    if (!clients.size) { nav.cancel(); finder.stop(); discord?.leave(); beni.closeCall(); }
  });
});

// ---- state to every participant, 4 Hz -------------------------------------------------------------
function people() {
  // Only the tracked person has a measured distance; place them along their bearing in the picture.
  const cp = beni.camPose, tr = beni.tracking;
  const t = beni.targets.find((p) => p.tracked);
  if (!cp || !t || !(tr?.horizontal_dis > 0 && tr.horizontal_dis < 65535)) return [];
  const r = pixelRay(t.x, t.y);
  const h = cp.yaw - Math.atan2(r.right, 1), d = tr.horizontal_dis / 100;
  return [{ x: cp.x + d * Math.cos(h), y: cp.y + d * Math.sin(h) }];
}

setInterval(() => {
  if (!clients.size) return;
  const voices = (discord?.members() ?? []).map((m) => ({ ...m, gain: mixer.gain.get(m.id) ?? 1, muted: mixer.muted.has(m.id) }));
  const msg = JSON.stringify({
    type: 'state',
    robot: beni.summary(),
    targets: beni.targets,
    find: { phase: finder.phase, note: finder.note, target: finder.targetId, goal: finder.goal?.kind === 'place' ? finder.goal.name : finder.goal ? 'a person' : null },
    jev: jev.summary(),
    brain: brain.up,
    nav: nav.summary(),
    pose: beni.pose,
    camYaw: beni.camPose?.yaw ?? null,
    // what the robot sees and is being told, for the page: sticks asked, head and camera angles, where the pose
    // comes from and how well it holds, and the spot the search is going to and the space it means to look at
    see: {
      sticks: beni.sent, headDeg: beni.digest.gimbal_01deg != null ? beni.digest.gimbal_01deg / 10 : null, tilt: beni.camTilt,
      lensM: beni.lensHeight, link: beni.snap?.bridge ?? null, spot: finder.doing?.point ?? null, look: finder.doing?.look ?? null,
    },
    hfovDeg: CAMERA.hfovDeg,
    trail: nav.trail.filter((_, i, a) => i % 3 === 0 || i === a.length - 1),
    people: people(),
    mapper: mapper.up,
    voices,
    master: mixer.master,
    clipGain: mixer.clipGain,
    clips: mixer.clips.length,
    audioToRobot: beni.audioLive,
    feed,
  });
  for (const ws of clients) ws.send(msg);
}, 250);

// Sound list and map grid are re-sent when they change.
let lastList = '', lastGrid = 0;
setInterval(() => {
  const s = JSON.stringify(sounds.list());
  if (s !== lastList) {
    lastList = s;
    for (const ws of clients) ws.send(JSON.stringify({ type: 'sounds', sounds: sounds.list() }));
  }
  if (mapper.map && mapper.map.rev !== lastGrid) {
    lastGrid = mapper.map.rev;
    const g = JSON.stringify({ type: 'grid', ...mapper.map });
    for (const ws of clients) ws.send(g);
  }
}, 1000);

let seq = 0;
beni.onJpeg = (jpeg, sent) => {
  const cp = sent === undefined ? beni.camPose : sent; // the pose that came with the picture, where the link sends one
  frame = { jpeg, seq: ++seq, pose: cp ? { ...cp, h: beni.lensHeight } : null };
  if (clients.size && beni.standing) jev.see(jpeg, beni.pose, cp); // Jev reads pictures while someone is here and Beni is up
  for (const ws of clients) if (ws.bufferedAmount < 1 << 20) ws.send(jpeg, { binary: true });
};

await sounds.loadFiles();
mixer.start();
beni.start();
await discord?.start();
server.listen(PORT, '127.0.0.1', () => log(`listening on :${PORT}${DEV ? '  (DEV: http://127.0.0.1:' + PORT + ')' : ''}${discord ? '' : '  (no DISCORD_BOT_TOKEN: bot off)'}`));

const bye = async () => { try { nav.cancel(); await beni.halt(); } finally { process.exit(0); } };
process.on('SIGINT', bye);
process.on('SIGTERM', bye);
