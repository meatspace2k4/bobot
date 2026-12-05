// Check on the soundboard sim (./start.sh sim): stand, hold the camera pitch stick at each value for 4 s and
// report the camera's true pitch (the sim's head IMU) and what Beni touched.
//   node tests/sim_tilt.mjs
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
const api = 'http://127.0.0.1:8767/api';
const post = (p, body) => fetch(api + p, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) });
const state = async () => (await (await fetch(api + '/state')).json()).data;
await post('/stand', { stand: true });
for (;;) { await sleep(300); if ((await state()).body_state.digest.robot_state === 3) break; }
await sleep(2000);
for (const pitch of [0, 0.5, 1, 0, -0.5, 0]) {
  const t0 = Date.now();
  while (Date.now() - t0 < 4000) { await post('/joystick/intent', { forward: 0, turn: 0, gimbal_yaw: 0, pitch }); await sleep(100); }
  const s = await state(), e = s.topics['device/data/robot/sdk_sensor_batch'].data.gimbal_imu[0].euler;
  console.log(`pitch stick ${pitch}: camera roll, pitch ${e.slice(0, 2).map((v) => (v * 180 / Math.PI).toFixed(1))} deg; at (${s.sim.true_pose.slice(0, 2).map((v) => v.toFixed(2))}); touched: ${s.sim.touched.join(', ') || 'nothing'}`);
}
