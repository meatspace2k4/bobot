// Check on the soundboard sim (./start.sh sim, freshly started; the person stands round the corner of the
// partition, out of sight from the start): press Find a person and report, from the sim's truth, the spots Beni
// went to look from, what it touched, and where it ended up relative to the person.
//   node tests/sim_find.mjs
import WebSocket from 'ws';
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
const PERSON = [4.2, -1.8]; // sim/sim_robot.py
const sim = async () => (await (await fetch('http://127.0.0.1:8767/api/state')).json()).data.sim;
const ws = new WebSocket('ws://127.0.0.1:8811/ws'); let last = null;
ws.on('message', (d, bin) => { if (bin) return; const m = JSON.parse(d); if (m.type === 'state') last = m; });
await new Promise((r) => ws.on('open', r)); ws.send(JSON.stringify({ type: 'hello', dev: true })); await sleep(800);
ws.send(JSON.stringify({ type: 'find' }));
const t0 = Date.now(); let path = 0, prev = (await sim()).true_pose, legs = [], goal = null;
while (Date.now() - t0 < 180000) {
  await sleep(200);
  const s = await sim(), p = s.true_pose;
  path += Math.hypot(p[0] - prev[0], p[1] - prev[1]); prev = p;
  const phase = last.find.phase;
  const g = last.nav.goal;
  if (g && (!goal || Math.hypot(g.x - goal.x, g.y - goal.y) > 0.3)) { goal = g; legs.push(`(${g.x.toFixed(1)}, ${g.y.toFixed(1)})`); }
  if (phase === 'with' || phase === 'idle') break;
}
if (last.find.phase === 'with') await sleep(4000); // the camera settling on their head
const all = (await (await fetch('http://127.0.0.1:8767/api/state')).json()).data;
const s = all.sim, p = s.true_pose, d = Math.hypot(PERSON[0] - p[0], PERSON[1] - p[1]);
const up = -all.topics['device/data/robot/sdk_sensor_batch'].data.gimbal_imu[0].euler[1] * 180 / Math.PI;
const box = (await (await fetch('http://127.0.0.1:8767/api/vision/targets')).json()).data?.targets?.[0];
console.log(`ended ${last.find.phase}${last.find.note ? ` (${last.find.note})` : ''} after ${((Date.now() - t0) / 1000).toFixed(0)} s: looked from ${legs.join(' ')}, ${path.toFixed(1)} m driven`);
console.log(`touched: ${s.touched.join(', ') || 'nothing'}; ${d.toFixed(2)} m from the person; camera tilted up ${up.toFixed(1)} deg${box ? `, the top of their outline ${(box.center_pos_y - box.height / 720 / 2).toFixed(2)} of the way down the picture` : ''}`);
ws.close(); await sleep(200);
process.exit(last.find.phase === 'with' && !s.touched.length ? 0 : 1);
