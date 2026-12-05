// 20 ms mixer. Inputs are 48 kHz mono s16 PCM: one queue per Discord speaker, plus soundboard clips.
// Two outputs per tick:
//   robot   = every voice + every clip (what Beni's speaker plays), with per-person and master volume
//   channel = clips only (what the bot plays back into the voice channel, so everyone hears the button)
export const RATE = 48000;
export const FRAME = 960; // samples in 20 ms

export class Mixer {
  constructor() {
    this.voices = new Map(); // userId -> Int16Array[] (frames waiting)
    this.clips = []; // { pcm: Int16Array, pos, toChannel }
    this.gain = new Map(); // userId -> 0..2 (default 1)
    this.muted = new Set(); // userIds not sent to the robot
    this.master = 1; // everything going to the robot
    this.clipGain = 1; // clips going to the robot
    this.onRobot = null; // (Int16Array | null) => void   null = silence this tick
    this.onChannel = null; // (Int16Array | null) => void
    this.timer = null;
    this.next = 0;
    this.stats = { ticks: 0, robotFrames: 0, late: 0 };
  }

  pushVoice(userId, frame) {
    let q = this.voices.get(userId);
    if (!q) this.voices.set(userId, (q = []));
    q.push(frame);
    if (q.length > 25) q.splice(0, q.length - 25); // speaker stalled us for 0.5 s: stay live
  }

  dropVoice(userId) {
    this.voices.delete(userId);
  }

  // toChannel: also play it back into the voice channel (false for Discord's native soundboard,
  // which every client already plays for itself).
  playClip(pcm, toChannel = true) {
    this.clips.push({ pcm, pos: 0, toChannel });
  }

  stopClips() {
    this.clips = [];
  }

  start() {
    this.next = performance.now();
    const loop = () => {
      const now = performance.now();
      let n = 0;
      while (now >= this.next && n < 5) {
        this.tick();
        this.next += 20;
        n++;
      }
      if (now - this.next > 200) {
        this.stats.late++;
        this.next = now;
      }
      this.timer = setTimeout(loop, Math.max(1, this.next - performance.now()));
    };
    loop();
  }

  stop() {
    clearTimeout(this.timer);
  }

  tick() {
    this.stats.ticks++;
    let clipSum = null; // clips the channel should hear
    let all = null; // everything the robot plays (float, before master volume)
    for (const c of this.clips) {
      all ??= new Float32Array(FRAME);
      if (c.toChannel) clipSum ??= new Float32Array(FRAME);
      const end = Math.min(c.pos + FRAME, c.pcm.length);
      for (let i = c.pos, j = 0; i < end; i++, j++) {
        all[j] += c.pcm[i] * this.clipGain;
        if (c.toChannel) clipSum[j] += c.pcm[i];
      }
      c.pos = end;
    }
    this.clips = this.clips.filter((c) => c.pos < c.pcm.length);

    for (const [id, q] of this.voices) {
      const f = q.shift();
      if (!f || this.muted.has(id)) continue;
      const g = this.gain.get(id) ?? 1;
      if (g === 0) continue;
      all ??= new Float32Array(FRAME);
      for (let i = 0; i < FRAME; i++) all[i] += f[i] * g;
    }

    if (all && this.master === 0) all = null;
    if (all) this.stats.robotFrames++;
    this.onRobot?.(all ? clamp(all, this.master) : null);
    this.onChannel?.(clipSum ? clamp(clipSum, 1) : null);
  }
}

function clamp(sum, gain) {
  const out = new Int16Array(FRAME);
  for (let i = 0; i < FRAME; i++) {
    const v = sum[i] * gain;
    out[i] = v > 32767 ? 32767 : v < -32768 ? -32768 : v;
  }
  return out;
}

export function stereoToMono(buf) {
  // buf: Buffer of interleaved s16le stereo
  const n = buf.length >> 2;
  const out = new Int16Array(n);
  for (let i = 0; i < n; i++) out[i] = (buf.readInt16LE(i * 4) + buf.readInt16LE(i * 4 + 2)) >> 1;
  return out;
}
