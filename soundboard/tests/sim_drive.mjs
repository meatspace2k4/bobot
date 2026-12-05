// Drive to a list of world points and report, from the sim's truth, what Beni touched on each leg.
import WebSocket from '/Users/johusha/bobot/soundboard/node_modules/ws/wrapper.mjs';
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
const goals = JSON.parse(process.argv[2]);
const sim = async () => (await (await fetch('http://127.0.0.1:8767/api/state')).json()).data.sim;
const ws = new WebSocket('ws://127.0.0.1:8811/ws'); let last = null;
ws.on('message', (d, bin) => { if (bin) return; const m = JSON.parse(d); if (m.type === 'state') last = m; });
await new Promise((r) => ws.on('open', r)); ws.send(JSON.stringify({ type: 'hello', dev: true })); await sleep(800);
if (!last.robot.standing) { ws.send(JSON.stringify({ type: 'stand', up: true })); await sleep(4000); }
let before = new Set((await sim()).touched);
for (const [x, y] of goals) {
  ws.send(JSON.stringify({ type: 'goto', x, y })); await sleep(700);
  const t0 = Date.now(); let routes = new Set(), notes = new Set();
  while (last.nav.phase === 'driving' && Date.now() - t0 < 45000) { routes.add(last.nav.route); if (last.nav.note) notes.add(last.nav.note); await sleep(200); }
  const s = await sim();
  const hit = s.touched.filter((n) => !before.has(n)); before = new Set(s.touched);
  console.log(`to (${x}, ${y}): ${last.nav.phase} at (${s.true_pose[0].toFixed(2)}, ${s.true_pose[1].toFixed(2)}) in ${((Date.now() - t0) / 1000).toFixed(0)}s, route ${[...routes].join('/')}, touched: ${hit.join(', ') || 'nothing'}${notes.size ? ' notes: ' + [...notes].join('; ') : ''}`);
  if (last.nav.phase === 'driving') { ws.send(JSON.stringify({ type: 'stop' })); await sleep(500); }
}
ws.close(); await sleep(200); process.exit(0);
