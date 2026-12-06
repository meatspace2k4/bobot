// Link to Beni through the oh-my-beni daemon (third_party/oh-my-beni), which holds the one official
// SDK session (TLS 1.3 PSK -> Zenoh -> WebRTC). This file is only HTTP/WebSocket calls to that daemon.
//   speaker : /cmd/audio/op_req + /data/audio/playback_data (Opus 48 kHz mono, 20 ms) via /api/topic/send
//   video   : /api/video/stream (JPEG frames the daemon decodes from the robot's H.265)
//   people  : /api/vision/targets (the robot's own person detector) + /api/tracking + /api/mode
//   motion  : /api/joystick/intent, /api/stand
import opus from '@discordjs/opus';

export class Beni {
  constructor({ url, log }) {
    this.url = url.replace(/\/$/, '');
    this.log = log;
    this.snap = null; // last /api/state snapshot
    this.odom = null; // last /api/odom (wheel + IMU filter in the daemon)
    this.vision = null; // last /api/vision/targets data
    this.frameSize = null; // { w, h } of the last JPEG
    this.onJpeg = null;
    this.enc = new opus.OpusEncoder(48000, 1);
    this.enc.setBitrate(32000);
    this.call = 'closed'; // closed | opening | open
    this.seq = 0;
    this.t0 = performance.now();
    this.queue = []; // encoded frames waiting for the daemon
    this.sending = false;
    this.lastAudio = 0;
    this.driving = false;
    this.sent = { forward: 0, turn: 0, head: 0, pitch: 0 };
    this.audioStats = { sent: 0, dropped: 0, failed: 0 };
  }

  get connected() { return !!this.snap?.body_state?.link?.connected && this.snap?.connection?.stage === 'online'; }
  get digest() { return this.snap?.body_state?.digest ?? {}; }
  get sched() { return this.vision?.scheduler_status ?? null; }
  get standing() { return this.connected && (this.sched ? this.sched.is_locked === 0 : this.digest.is_locked === 0); }
  get tracking() { return this.vision?.tracking_status ?? null; }
  // Pose in the daemon's odometry frame: metres, yaw counter-clockwise from the start heading.
  get pose() { return this.odom ? { x: this.odom.x, y: this.odom.y, yaw: this.odom.yaw } : null; }
  get gimbalRad() { return ((this.digest.gimbal_01deg ?? 0) / 10) * Math.PI / 180; } // + = head turned right
  // Camera tilt from the head's own IMU (sdk_sensor_batch gimbal_imu euler = [roll, pitch, yaw] rad, read as
  // the daemon reads the body IMU: x forward, y left, z up). pitch + = looking up, roll + = right side down.
  get camTilt() {
    const s = this.snap?.topics?.['device/data/robot/sdk_sensor_batch']?.data?.gimbal_imu?.at(-1);
    return s?.online ? { pitch: -s.euler[1], roll: s.euler[0] } : null;
  }
  // Where the camera points: body yaw minus the head's right-turn, tilt from the head IMU.
  get camPose() {
    const p = this.pose, t = this.camTilt;
    return p && t ? { x: p.x, y: p.y, yaw: p.yaw - this.gimbalRad, pitch: t.pitch, roll: t.roll } : null;
  }
  get lensHeight() { return (this.digest.camera_lens_height_cm ?? 25) / 100; }
  get obstacleCm() { const o = this.digest.obstacle_cm; return o > 0 && o < 0xffff ? o : null; }
  get audioLive() { return this.call === 'open' && performance.now() - this.lastAudio < 300; }

  // Person boxes, normalised to the picture (0..1).
  get targets() {
    const w = this.frameSize?.w ?? 960, h = this.frameSize?.h ?? 720;
    return (this.vision?.targets ?? []).map((t) => ({
      id: t.id, x: t.center_pos_x, y: t.center_pos_y, w: t.width / w, h: t.height / h, tracked: t.target_state === 1,
    }));
  }

  summary() {
    return {
      connected: this.connected,
      mock: (this.snap?.connection?.robot_addr ?? '').startsWith('127.0.0.1'),
      standing: this.standing,
      state: this.digest.robot_state ?? null,
      battery: this.digest.battery_soc ?? null,
      mode: this.snap?.body_state?.mode ?? null,
      gimbalDeg: this.digest.gimbal_01deg != null ? this.digest.gimbal_01deg / 10 : null,
      obstacleCm: this.obstacleCm,
      faults: (this.snap?.hms_faults ?? []).length,
    };
  }

  start() {
    this.stateLoop();
    this.odomLoop();
    this.visionLoop();
    this.videoLoop();
  }

  async post(path, body) {
    const r = await fetch(this.url + path, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body ?? {}) });
    const j = await r.json().catch(() => ({ ok: false, error: `HTTP ${r.status}` }));
    if (!j.ok) throw new Error(`${path}: ${j.error ?? r.status}`);
    return j;
  }

  // ---- state ----------------------------------------------------------------------------------
  // Full snapshot (posture, head angle and tilt, battery, lens height) and odometry, both at 20 Hz:
  // each camera picture is paired with the pose current when it arrives.
  async stateLoop() {
    for (;;) {
      const was = this.connected;
      try {
        const j = await (await fetch(this.url + '/api/state')).json();
        this.snap = j.ok ? j.data : null;
      } catch { this.snap = null; }
      if (this.connected !== was) {
        this.log(this.connected ? 'Beni link online' : 'Beni link offline');
        if (!this.connected) this.call = 'closed';
      }
      await new Promise((r) => setTimeout(r, 50));
    }
  }

  async odomLoop() {
    for (;;) {
      try {
        const j = await (await fetch(this.url + '/api/odom')).json();
        this.odom = j.ok ? j.data : null;
      } catch { this.odom = null; }
      await new Promise((r) => setTimeout(r, 50));
    }
  }

  // Also keeps the camera preview on: the daemon re-enables it when frames stop.
  async visionLoop() {
    for (;;) {
      try {
        const j = await (await fetch(this.url + '/api/vision/targets')).json();
        this.vision = j.ok ? j.data : null;
      } catch { this.vision = null; }
      await new Promise((r) => setTimeout(r, 200));
    }
  }

  // ---- video ----------------------------------------------------------------------------------
  async videoLoop() {
    for (;;) {
      try {
        if (!this.connected) throw new Error('offline');
        await this.post('/api/preview', { enabled: true });
        const r = await fetch(this.url + '/api/video/stream?camera=main');
        let buf = Buffer.alloc(0);
        for await (const chunk of r.body) {
          buf = buf.length ? Buffer.concat([buf, chunk]) : Buffer.from(chunk);
          for (;;) {
            const head = buf.indexOf('\r\n\r\n');
            if (head < 0) break;
            const part = buf.subarray(0, head).toString('latin1');
            const len = Number(/Content-Length:\s*(\d+)/i.exec(part)?.[1]);
            if (!len) { buf = buf.subarray(head + 4); continue; }
            if (buf.length < head + 4 + len) break;
            const jpeg = buf.subarray(head + 4, head + 4 + len);
            buf = buf.subarray(head + 4 + len);
            this.frameSize = jpegSize(jpeg) ?? this.frameSize;
            // A link that works the pose out from the pictures (bridge/bridge_robot.py) sends each picture with the
            // camera pose worked out for it, or null when there is none for it. Other links send no X-Pose.
            const sent = /X-Pose:\s*(.*)/i.exec(part)?.[1];
            const p = sent === undefined ? undefined : JSON.parse(sent);
            this.onJpeg?.(Buffer.from(jpeg), p && { x: p.x, y: p.y, yaw: p.yaw + p.head, pitch: p.pitch, roll: p.roll });
          }
        }
      } catch { /* retry below */ }
      await new Promise((r) => setTimeout(r, 1500));
    }
  }

  // ---- speaker --------------------------------------------------------------------------------
  // One 20 ms frame of 48 kHz mono PCM from the mixer, or null when nothing is playing.
  audio(frame) {
    if (!frame || !this.connected) return;
    if (this.call === 'closed') this.openCall();
    this.lastAudio = performance.now();
    const pkt = this.enc.encode(Buffer.from(frame.buffer, frame.byteOffset, frame.byteLength));
    if (this.queue.length >= 10) { this.queue.shift(); this.audioStats.dropped++; } // daemon stalled 200 ms: stay live
    this.queue.push({
      encoding_type: 0, sample_rate: 48000, channels: 1, frame_duration_ms: 20,
      timestamp: Math.round(performance.now() - this.t0) >>> 0,
      seq_num_audio: this.seq++, data_size: pkt.length, data: 'hex:' + pkt.toString('hex'),
    });
    if (this.call === 'open') this.pump();
  }

  async openCall() {
    if (this.call !== 'closed' || !this.connected) return;
    this.call = 'opening';
    try {
      const j = await this.post('/api/topic/send', { topic: '/cmd/audio/op_req', data: { operation_type: 0 }, rpc: true });
      const ret = j.data?.data?.ret_code ?? j.data?.ret_code;
      if (ret !== 0) throw new Error('op_rsp ret_code ' + ret);
      this.call = 'open';
      this.log('speaker call open');
      this.pump();
    } catch (e) {
      this.log('speaker call failed:', e.message);
      setTimeout(() => { if (this.call === 'opening') this.call = 'closed'; }, 1000);
    }
  }

  async closeCall() {
    if (this.call !== 'open') return;
    this.call = 'closed';
    this.queue = [];
    await this.post('/api/topic/send', { topic: '/cmd/audio/op_req', data: { operation_type: 1 }, rpc: true }).catch(() => {});
    this.log('speaker call closed');
  }

  async pump() {
    if (this.sending) return;
    this.sending = true;
    while (this.queue.length) {
      const data = this.queue.shift();
      try {
        await this.post('/api/topic/send', { topic: '/data/audio/playback_data', data, rpc: false });
        this.audioStats.sent++;
      } catch (e) {
        if (this.audioStats.failed++ % 50 === 0) this.log('speaker frame failed:', e.message);
      }
    }
    this.sending = false;
  }

  // ---- motion ---------------------------------------------------------------------------------
  // forward, turn (+ = right), head (+ = pan right): -1..1. The daemon drops an intent after 200 ms,
  // so callers keep sending while they want motion and send one zero to stop.
  // pitch (+ = camera up): a held camera angle, -1..1; it returns to level when the intents stop.
  drive(forward, turn, head = 0, pitch = 0) {
    const moving = forward !== 0 || turn !== 0 || head !== 0 || pitch !== 0;
    this.sent = { forward, turn, head, pitch }; // what was last asked of Beni, for the page
    if (!moving && !this.driving) return;
    this.driving = moving;
    if (!this.connected) return;
    this.post('/api/joystick/intent', { forward, turn, gimbal_yaw: head, pitch }).catch((e) => this.driveErr(e));
  }

  driveErr(e) {
    const now = performance.now();
    if (now - (this.lastDriveErr ?? 0) > 2000) { this.lastDriveErr = now; this.log('drive refused:', e.message); }
  }

  stand(up) { return this.post('/api/stand', { stand: up }); }
  track(id, start) { return this.post('/api/tracking', { selected_id: id, start }); }
  mode(sub_mode, extra = {}) { return this.post('/api/mode', { mission_id: 1, sub_mode, ...extra }); }

  gesture(kind) { return this.post('/api/gesture', { kind }); }
  sfx(id) { return this.post('/api/sfx', { sound_effect_id: id }); }

  // Neutral sticks, back to Manual.
  async halt() {
    this.driving = false;
    if (!this.connected) return;
    await this.post('/api/joystick/intent', { forward: 0, turn: 0, gimbal_yaw: 0, pitch: 0 }).catch(() => {});
    if (this.sched && this.sched.sub_mode !== 0) await this.mode(0).catch((e) => this.log('mode manual:', e.message));
  }
}

function jpegSize(b) {
  for (let i = 2; i + 9 < b.length;) {
    if (b[i] !== 0xff) return null;
    const m = b[i + 1];
    if (m >= 0xc0 && m <= 0xcf && m !== 0xc4 && m !== 0xc8 && m !== 0xcc) return { h: b.readUInt16BE(i + 5), w: b.readUInt16BE(i + 7) };
    i += 2 + b.readUInt16BE(i + 2);
  }
  return null;
}
