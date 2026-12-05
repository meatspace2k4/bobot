// Client for the mapper sidecar (mapper/mapper.py). Everything here is optional: when the sidecar is
// not running each call resolves to null and the caller falls back to plain geometry.
export class Mapper {
  constructor({ url, log }) {
    this.url = url?.replace(/\/$/, '') ?? null;
    this.log = log;
    this.map = null; // { res, cells: [[ix, iy, state]], frames, age }
    this.up = false;
    if (this.url) this.loop();
  }

  async get(path) {
    if (!this.url) return null;
    try {
      const r = await fetch(this.url + path, { signal: AbortSignal.timeout(1500) });
      if (!r.ok) return null;
      return await r.json();
    } catch { return null; }
  }

  async loop() {
    for (;;) {
      const m = await this.get('/map');
      if (!!m !== this.up) { this.up = !!m; this.log(m ? 'mapper online' : 'mapper offline'); }
      this.map = m;
      await new Promise((r) => setTimeout(r, 1000));
    }
  }

  // World floor point under a picture pixel, from the latest depth map. -> { x, y } | null
  point(x, y) { return this.get(`/point?x=${x}&y=${y}`).then((j) => j?.point ?? null); }
  // Waypoints from the robot to a goal through mapped free space. -> [{x, y}] | null
  plan(from, to) { return this.get(`/plan?fx=${from.x}&fy=${from.y}&tx=${to.x}&ty=${to.y}`).then((j) => j?.path ?? null); }
  // Nearest reachable edge of unmapped space. -> { path: [{x, y}] } | null
  frontier(from) { return this.get(`/frontier?fx=${from.x}&fy=${from.y}`).then((j) => (j?.path?.length ? j.path : null)); }
}
