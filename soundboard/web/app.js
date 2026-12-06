import { DiscordSDK } from '@discord/embedded-app-sdk';

const inDiscord = location.hostname.endsWith('discordsays.com');
const base = inDiscord ? '/.proxy' : '';
const $ = (id) => document.getElementById(id);
const el = (tag, cls, text) => { const e = document.createElement(tag); if (cls) e.className = cls; if (text != null) e.textContent = text; return e; };
const svg = (tag, attrs) => { const e = document.createElementNS('http://www.w3.org/2000/svg', tag); for (const k in attrs) e.setAttribute(k, attrs[k]); return e; };
const pct = (g) => `${Math.round(g * 100)}%`;
const veil = (t) => { $('veil').hidden = !t; if (t) $('veil').textContent = t; };

let ws = null;
let state = null;
let grid = null; // { res, cells: [[ix, iy, occupied]] } from the mapper
let lastTap = null; // { x, y, at } for the ring on the picture

async function hello() {
  const cfg = await (await fetch(`${base}/api/config`)).json();
  if (!inDiscord) {
    if (!cfg.dev) throw new Error('Open this from the Discord Activity.');
    return { type: 'hello', dev: true };
  }
  const sdk = new DiscordSDK(cfg.clientId);
  await sdk.ready();
  const { code } = await sdk.commands.authorize({
    client_id: cfg.clientId, response_type: 'code', state: '', prompt: 'none', scope: ['identify', 'guilds'],
  });
  const r = await fetch(`${base}/api/token`, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ code }) });
  if (!r.ok) throw new Error('Discord sign-in failed');
  const { access_token } = await r.json();
  await sdk.commands.authenticate({ access_token });
  if (!sdk.guildId || !sdk.channelId) throw new Error('Start this Activity from a server voice channel.');
  return { type: 'hello', token: access_token, guildId: sdk.guildId, channelId: sdk.channelId };
}

function connect(first) {
  ws = new WebSocket(`${location.protocol === 'https:' ? 'wss' : 'ws'}://${location.host}${base}/ws`);
  ws.binaryType = 'blob';
  ws.onopen = () => ws.send(JSON.stringify(first));
  ws.onmessage = (ev) => {
    if (typeof ev.data !== 'string') return picture(ev.data);
    const m = JSON.parse(ev.data);
    if (m.type === 'state') render((state = m));
    else if (m.type === 'sounds') board(m.sounds);
    else if (m.type === 'grid') grid = m;
    else if (m.type === 'toast') toast(m.message);
    else if (m.type === 'error') veil(m.message);
    else if (m.type === 'ready') veil('');
  };
  ws.onclose = () => { veil('Disconnected. Reconnecting…'); setTimeout(() => connect(first), 1500); };
}

const send = (m) => { if (ws?.readyState === 1) ws.send(JSON.stringify(m)); };

let toastTimer = null;
function toast(text) {
  $('toast').textContent = text;
  $('toast').hidden = false;
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => ($('toast').hidden = true), 4000);
}

let lastUrl = null;
function picture(blob) {
  const url = URL.createObjectURL(blob);
  $('video').src = url;
  if (lastUrl) URL.revokeObjectURL(lastUrl);
  lastUrl = url;
}

// ---- render ----------------------------------------------------------------------------------------
const FIND = { idle: 'Find a person', standing: 'Standing up…', recalling: 'Going to where a person was…', thinking: 'Looking…', exploring: 'Looking…', facing: 'Looking…', going: 'On the way…', approaching: 'Going to them…', with: 'With them — tap to end' };
const LEVEL = ['open floor', 'clear for a bit', 'something near', 'right in front'];

// Jev's levels for the current picture, and which models are running.
function reads(s) {
  const j = s.jev, box = $('reads');
  $('minds').textContent = `Jev ${j.status === 'ok' ? 'on' : j.status} · local model ${s.brain ? 'on' : 'off'}`;
  if (!j.reads) {
    box.replaceChildren(el('div', 'off', j.status === 'no key' ? 'Jev is not reading pictures: no TYPESAFE_API_KEY in soundboard/.env.' : j.status === 'ok' || j.status === 'starting' ? 'Waiting for a picture while Beni is standing.' : j.status));
    return;
  }
  const r = j.reads, row = (k, v, warn) => [el('dt', null, k), el('dd', warn ? 'warn' : null, v)];
  const lv = (x) => `${LEVEL[Math.round(x)]} (${x.toFixed(1)})`;
  box.replaceChildren(
    ...row('Ahead', lv(r.path), r.path >= 1.5), ...row('Left', lv(r.left)), ...row('Right', lv(r.right)),
    ...row('On the floor ahead', `${Math.round(r.thing * 100)}% an object`, r.thing > 0.7),
    ...row('Person', `${Math.round(r.person * 100)}%`),
    ...row('Room', r.roomFits > 0.7 ? `${r.room.replace('_', ' ')} (${Math.round(r.roomP * 100)}%)` : 'cannot tell'),
    ...row('Answer time', `${r.ms} ms`),
  );
}

// What Beni is being told and where it believes it is: the sticks asked of it, the head and camera angles, the
// pose, and (on the Pi bridge) how the camera-worked pose is holding.
function sees(s) {
  const v = s.see, deg = (r) => `${(r * 180 / Math.PI).toFixed(1)}°`, row = (k, t, warn) => [el('dt', null, k), el('dd', warn ? 'warn' : null, t)];
  const st = v.sticks, l = v.link;
  const rows = [
    ...row('Sticks asked', st ? `forward ${st.forward.toFixed(2)} · turn ${st.turn.toFixed(2)} · head ${st.head.toFixed(2)} · tilt ${st.pitch.toFixed(2)}` : 'none yet'),
    ...row('Head', v.headDeg != null ? `${v.headDeg.toFixed(1)}° ${v.headDeg > 0.5 ? 'right' : v.headDeg < -0.5 ? 'left' : 'centred'}` : 'not known until Beni stands', v.headDeg == null),
    ...row('Camera', v.tilt ? `${deg(v.tilt.pitch)} ${v.tilt.pitch >= 0 ? 'up' : 'down'} · roll ${deg(v.tilt.roll)} · lens ${Math.round(v.lensM * 100)} cm up` : 'tilt not known', !v.tilt),
    ...row('Position', s.pose ? `${s.pose.x.toFixed(2)} m ahead · ${s.pose.y.toFixed(2)} m left · facing ${deg(s.pose.yaw)}` : 'none', !s.pose),
  ];
  if (l) {
    rows.push(...row('Pose from the camera', `${l.points} points followed · ${l.keys} depth pictures · ${l.lost} pictures with no pose`, !s.pose && s.robot.standing));
    rows.push(...row('Pictures', `${l.fps} a second${l.depth_error ? ' · depth model: ' + l.depth_error : ''}`, !!l.depth_error));
  }
  if (v.spot) rows.push(...row('Search', `going to ${v.spot.x.toFixed(2)}, ${v.spot.y.toFixed(2)} to look at ${v.look.x.toFixed(2)}, ${v.look.y.toFixed(2)}`));
  $('sees').replaceChildren(...rows);
  $('posenote').textContent = l ? 'position from the camera' : 'position from wheels + IMU';
}

function render(s) {
  const r = s.robot;
  const bits = [r.connected ? (r.mock ? 'Mock robot' : 'Beni') : 'Beni offline'];
  if (r.connected) {
    bits.push(r.standing ? 'standing' : 'sitting');
    if (r.battery != null) bits.push(`${r.battery}%`);
    if (r.mode && r.mode !== 'READY') bits.push(r.mode.toLowerCase());
    if (r.faults) bits.push(`${r.faults} fault${r.faults > 1 ? 's' : ''}`);
  }
  $('chip').textContent = bits.join(' · ');

  const n = s.nav, f = s.find;
  let chip = '', warn = false;
  if (f.phase !== 'idle') chip = [f.goal ? `Goal: ${f.goal}` : '', FIND[f.phase]?.replace(' — tap to end', ''), f.note, n.note].filter(Boolean).join(' · ');
  else if (f.note) { chip = f.note; warn = true; }
  else if (n.phase === 'driving') chip = [`Going to the spot${n.by ? ' · ' + n.by : ''}`, n.route === 'map' ? '' : 'mapping the way there', n.note].filter(Boolean).join(' · ');
  else if (n.phase === 'turning') chip = 'Turning';
  else if (n.phase === 'blocked') { chip = 'Stopped: something is in the way'; warn = true; }
  else if (n.phase === 'arrived') chip = 'Arrived';
  $('navchip').hidden = !chip;
  $('navchip').textContent = chip;
  $('navchip').classList.toggle('warn', warn);

  $('stand').textContent = r.standing ? 'Sit' : 'Stand';
  $('stand').disabled = $('find').disabled = !r.connected;
  for (const b of document.querySelectorAll('#react button')) b.disabled = !r.connected;
  $('find').classList.toggle('on', f.phase !== 'idle');
  $('find').textContent = f.phase !== 'idle' && f.goal !== 'a person' ? 'Stop the errand' : FIND[f.phase] ?? f.phase;
  $('go').disabled = !r.connected || !s.brain;
  reads(s);
  sees(s);
  $('live').classList.toggle('on', s.audioToRobot);
  const from = s.see.link ? 'position from the camera' : 'position from wheels + IMU';
  $('mapnote').textContent = s.mapper ? `${from}, floor from depth` : from;

  const ov = $('overlay');
  ov.replaceChildren();
  // Jev's boxes on the picture it answered about: the person, what shows the room, the place being looked for
  const jr = s.jev.reads;
  const jbox = (b, cls, label) => {
    if (!b) return;
    ov.append(svg('rect', { x: b.left, y: b.top, width: b.right - b.left, height: b.bottom - b.top, rx: 0.01, class: cls }));
    const t = svg('text', { x: b.left + 0.008, y: b.top + 0.035, class: cls }); t.textContent = label; ov.append(t);
  };
  if (jr) {
    if (jr.person > 0.7) jbox(jr.personBox, 'jev person', `person ${Math.round(jr.person * 100)}%`);
    if (jr.roomFits > 0.7) jbox(jr.roomBox, 'jev room', jr.room.replace('_', ' '));
    if (jr.goal && jr.atGoal > 0.7) jbox(jr.goalBox, 'jev goal', jr.goal);
  }
  for (const t of s.targets ?? []) {
    ov.append(svg('rect', { x: t.x - t.w / 2, y: t.y - t.h / 2, width: t.w, height: t.h, rx: 0.01, ...(t.tracked ? { class: 'tracked' } : {}) }));
  }
  if (lastTap && performance.now() - lastTap.at < 1200) ov.append(svg('circle', { cx: lastTap.x, cy: lastTap.y, r: 0.025 }));

  if (document.activeElement !== $('master')) { $('master').value = s.master; $('masterOut').textContent = pct(s.master); }
  if (document.activeElement !== $('clipvol')) { $('clipvol').value = s.clipGain; $('clipOut').textContent = pct(s.clipGain); }
  voices(s.voices);
  feed(s.feed);
  drawMap(s);
}

const rows = new Map(); // userId -> { row, range, out, mute }
function voices(list) {
  const box = $('voices');
  const seen = new Set();
  for (const v of list) {
    seen.add(v.id);
    let r = rows.get(v.id);
    if (!r) {
      const row = el('div', 'row');
      const pic = v.avatar ? Object.assign(el('img'), { src: v.avatar, alt: '' }) : el('span', 'ph');
      const name = el('span', 'name', v.name);
      const range = Object.assign(el('input'), { type: 'range', min: 0, max: 2, step: 0.05 });
      const out = el('output');
      const mute = el('button', null, 'Mute');
      range.oninput = () => { out.textContent = pct(+range.value); send({ type: 'vol', user: v.id, gain: +range.value }); };
      mute.onclick = () => send({ type: 'mute', user: v.id, muted: !row.classList.contains('muted') });
      row.append(pic, name, range, out, mute);
      box.append(row);
      rows.set(v.id, (r = { row, range, out, mute }));
    }
    r.row.classList.toggle('speaking', v.speaking && !v.muted);
    r.row.classList.toggle('muted', v.muted);
    r.mute.textContent = v.muted ? 'Unmute' : 'Mute';
    if (document.activeElement !== r.range) { r.range.value = v.gain; r.out.textContent = pct(v.gain); }
  }
  for (const [id, r] of rows) if (!seen.has(id)) { r.row.remove(); rows.delete(id); }
  let empty = box.querySelector('.empty');
  if (!list.length && !empty) box.append(el('div', 'empty', 'Nobody is in the voice channel yet.'));
  if (list.length && empty) empty.remove();
}

let feedKey = '';
function feed(items) {
  const key = items.map((i) => i.at).join();
  if (key === feedKey) return;
  feedKey = key;
  const ul = $('feed');
  ul.replaceChildren(...(items.length ? items.map((i) => el('li', null, i.text)) : [el('li', 'empty', 'Nothing yet.')]));
}

function board(sounds) {
  const box = $('board');
  box.replaceChildren();
  for (const s of sounds) {
    const b = el('button');
    b.append(el('span', 'e', s.emoji ?? '🔊'), el('span', null, s.name));
    b.onclick = () => { send({ type: 'play', id: s.id }); b.classList.add('hit'); setTimeout(() => b.classList.remove('hit'), 250); };
    box.append(b);
  }
}

// ---- map -------------------------------------------------------------------------------------------
// World frame: metres, x forward from where Beni started, y to its left. Drawn with Beni's start
// heading pointing up. The view follows everything known: trail, goal, mapped cells.
let mapView = null; // how the last drawing placed the world on the canvas, for taps on the map
function drawMap(s) {
  const c = $('map'), g = c.getContext('2d');
  const W = c.width, H = c.height;
  g.fillStyle = '#0c0e12';
  g.fillRect(0, 0, W, H);
  const pts = [...(s.trail ?? []), ...(s.nav.path ?? []), ...(s.people ?? [])];
  if (s.pose) pts.push(s.pose);
  if (grid) for (const [ix, iy] of grid.cells) pts.push({ x: ix * grid.res, y: iy * grid.res });
  if (!pts.length) {
    g.fillStyle = '#8d94a5'; g.font = '22px system-ui'; g.textAlign = 'center';
    g.fillText('No position yet', W / 2, H / 2);
    return;
  }
  let x0 = Infinity, x1 = -Infinity, y0 = Infinity, y1 = -Infinity;
  for (const p of pts) { x0 = Math.min(x0, p.x); x1 = Math.max(x1, p.x); y0 = Math.min(y0, p.y); y1 = Math.max(y1, p.y); }
  const cx = (x0 + x1) / 2, cy = (y0 + y1) / 2;
  // pixels per metre: fit everything with a margin, never closer than 4 m x 3 m
  const k = Math.min(W / Math.max(4, (y1 - y0) * 1.25 + 1), H / Math.max(3, (x1 - x0) * 1.25 + 1));
  const px = (p) => [W / 2 - (p.y - cy) * k, H / 2 - (p.x - cx) * k]; // +x up, +y left
  mapView = { cx, cy, k, W, H };

  // 1 m grid lines
  g.strokeStyle = '#191d26'; g.lineWidth = 1;
  for (let m = Math.floor(cx - H / k); m <= cx + H / k; m++) { const [, y] = px({ x: m, y: 0 }); g.beginPath(); g.moveTo(0, y); g.lineTo(W, y); g.stroke(); }
  for (let m = Math.floor(cy - W / k); m <= cy + W / k; m++) { const [x] = px({ x: 0, y: m }); g.beginPath(); g.moveTo(x, 0); g.lineTo(x, H); g.stroke(); }

  if (grid) {
    const sz = Math.max(2, grid.res * k + 0.5);
    for (const [ix, iy, occ] of grid.cells) {
      const [x, y] = px({ x: ix * grid.res, y: iy * grid.res });
      g.fillStyle = occ ? '#e9ebf0' : '#1f2a2a';
      g.fillRect(x - sz / 2, y - sz / 2, sz, sz);
    }
  }

  if (s.trail?.length > 1) {
    g.strokeStyle = '#5b7cfa'; g.lineWidth = 3; g.lineJoin = 'round'; g.beginPath();
    s.trail.forEach((p, i) => { const [x, y] = px(p); i ? g.lineTo(x, y) : g.moveTo(x, y); });
    g.stroke();
  }
  if (s.nav.path?.length && s.pose) {
    g.strokeStyle = '#37c98b'; g.lineWidth = 2; g.setLineDash([8, 6]); g.beginPath();
    g.moveTo(...px(s.pose));
    for (const p of s.nav.path) g.lineTo(...px(p));
    g.stroke(); g.setLineDash([]);
    const [x, y] = px(s.nav.goal);
    g.fillStyle = '#37c98b'; g.beginPath(); g.arc(x, y, 8, 0, 7); g.fill();
  }
  if (s.see.spot) { // the search: the spot it is going to, and the space it means to look at from there
    const [x, y] = px(s.see.spot), [lx, ly] = px(s.see.look);
    g.strokeStyle = '#f2b53f'; g.lineWidth = 2; g.setLineDash([4, 5]); g.beginPath(); g.moveTo(x, y); g.lineTo(lx, ly); g.stroke(); g.setLineDash([]);
    g.beginPath(); g.arc(x, y, 7, 0, 7); g.stroke();
    g.beginPath(); g.moveTo(lx - 7, ly - 7); g.lineTo(lx + 7, ly + 7); g.moveTo(lx + 7, ly - 7); g.lineTo(lx - 7, ly + 7); g.stroke();
  }
  for (const p of s.jev?.places ?? []) { // rooms Jev has recognised, at the spot Beni saw them from
    const [x, y] = px(p);
    g.fillStyle = '#b48cf2'; g.beginPath(); g.arc(x, y, 6, 0, 7); g.fill();
    g.font = '14px system-ui'; g.textAlign = 'left'; g.textBaseline = 'middle'; g.fillText(p.name.replace('_', ' '), x + 10, y);
  }
  for (const p of s.people ?? []) {
    const [x, y] = px(p);
    g.fillStyle = '#f2b53f'; g.beginPath(); g.arc(x, y, 10, 0, 7); g.fill();
    g.fillStyle = '#111318'; g.font = 'bold 13px system-ui'; g.textAlign = 'center'; g.textBaseline = 'middle'; g.fillText('P', x, y + 1);
  }
  if (s.pose) {
    const [x, y] = px(s.pose);
    if (s.camYaw != null) { // camera view wedge
      const a = -Math.PI / 2 - s.camYaw, half = (s.hfovDeg / 2) * Math.PI / 180;
      g.fillStyle = 'rgba(91,124,250,.14)'; g.beginPath(); g.moveTo(x, y); g.arc(x, y, 1.5 * k, a - half, a + half); g.closePath(); g.fill();
    }
    const a = -Math.PI / 2 - s.pose.yaw;
    g.save(); g.translate(x, y); g.rotate(a);
    g.fillStyle = '#fff'; g.beginPath(); g.moveTo(14, 0); g.lineTo(-9, 9); g.lineTo(-5, 0); g.lineTo(-9, -9); g.closePath(); g.fill();
    g.restore();
  }
}

// ---- input -----------------------------------------------------------------------------------------
const stage = $('stage');
stage.addEventListener('click', (ev) => {
  const r = stage.getBoundingClientRect();
  const x = Math.min(1, Math.max(0, (ev.clientX - r.left) / r.width)), y = Math.min(1, Math.max(0, (ev.clientY - r.top) / r.height));
  lastTap = { x, y, at: performance.now() };
  send({ type: 'tap', x, y });
});

$('find').onclick = () => send({ type: state?.find.phase === 'idle' ? 'find' : 'findStop' });
// Tap the map: send Beni to that point.
$('map').addEventListener('click', (ev) => {
  if (!mapView) return;
  const r = $('map').getBoundingClientRect(), v = mapView;
  const cxp = (ev.clientX - r.left) / r.width * v.W, cyp = (ev.clientY - r.top) / r.height * v.H;
  send({ type: 'goto', x: v.cx + (v.H / 2 - cyp) / v.k, y: v.cy + (v.W / 2 - cxp) / v.k });
});
$('say').onsubmit = (ev) => {
  ev.preventDefault();
  const text = $('cmd').value.trim();
  if (!text) return;
  send({ type: 'command', text });
  $('cmd').value = '';
};
$('stand').onclick = () => send({ type: 'stand', up: !state?.robot.standing });
$('stop').onclick = () => send({ type: 'stop' });
for (const b of document.querySelectorAll('#react button')) {
  b.onclick = () => send(b.dataset.gesture ? { type: 'gesture', kind: b.dataset.gesture } : { type: 'sfx', id: +b.dataset.sfx });
}
$('master').oninput = () => { $('masterOut').textContent = pct(+$('master').value); send({ type: 'master', gain: +$('master').value }); };
$('clipvol').oninput = () => { $('clipOut').textContent = pct(+$('clipvol').value); send({ type: 'clipvol', gain: +$('clipvol').value }); };
$('file').onchange = async () => {
  const f = $('file').files[0];
  $('file').value = '';
  if (!f || ws?.readyState !== 1) return;
  if (f.size > 5 << 20) return toast('That file is over 5 MB.');
  send({ type: 'upload', name: f.name, size: f.size });
  ws.send(await f.arrayBuffer());
};

hello().then(connect).catch((e) => veil(e.message ?? String(e)));
