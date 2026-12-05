// Client for the mapper sidecar (mapper/mapper.py): the occupancy map, and the planner's answers about it.
// When the sidecar is not running every call resolves to null and `up` is false (shown in the Activity).
export class Mapper {
  constructor({ url, log }) {
    this.url = url?.replace(/\/$/, '') ?? null;
    this.log = log;
    this.map = null; // { rev, res, cells: [[ix, iy, occupied]], frames }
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
      await new Promise((r) => setTimeout(r, 500));
    }
  }

  // World floor point under a picture pixel, when the latest picture shows floor there. -> { x, y } | null
  point(x, y) { return this.get(`/point?x=${x}&y=${y}`).then((j) => j?.point ?? null); }
  // Where the nearest thing stands in the part of the view from `from` between the yaws `left` and `right`, from
  // the mapped picture taken there. -> { x, y } | null (no mapped picture from there looks that way, or no floor in it)
  end(from, left, right) { return this.get(`/end?fx=${from.x}&fy=${from.y}&left=${left}&right=${right}`).then((j) => j?.point ?? null); }
  // Which way to drive now to get from `from` to `to` through mapped free space.
  // The route ends at the reachable spot nearest `to`; `reached` says whether that is the destination.
  // -> { heading, dist, reached, end: {x, y}, path: [{x, y}] } | null (nothing mapped around `from` yet, or mapper down)
  heading(from, to) {
    return this.get(`/heading?fx=${from.x}&fy=${from.y}&tx=${to.x}&ty=${to.y}`).then((j) => (j?.heading != null ? j : null));
  }
  // The robot's own range sensor reads `r` metres to something straight ahead of `pose`.
  measured(pose, r) { return this.get(`/measured?x=${pose.x}&y=${pose.y}&yaw=${pose.yaw}&r=${r}`); }
  // A search begins: nothing has been looked at yet. -> the mapper's picture count now | null (mapper down)
  look() { return this.get('/look').then((j) => j?.frames ?? null); }
  // Reachable edges of what the camera has looked at since look(), nearest first. -> [{ id, x, y, width, dist }] | null (mapper down)
  frontiers(from) { return this.get(`/frontiers?fx=${from.x}&fy=${from.y}`).then((j) => j?.frontiers ?? null); }
}
