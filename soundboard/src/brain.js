// Client for the brain sidecar (brain/brain.py): the local language model that picks what to do next.
// A call that fails or returns an unusable answer throws; callers show the error, they do not guess.
export class Brain {
  constructor({ url, log }) {
    this.url = url.replace(/\/$/, '');
    this.log = log;
    this.up = false;
    this.model = null;
    this.loop();
  }

  async loop() {
    for (;;) {
      let j = null;
      try { j = await (await fetch(this.url + '/health', { signal: AbortSignal.timeout(1500) })).json(); } catch { /* down */ }
      if (!!j !== this.up) { this.up = !!j; this.model = j?.model ?? null; this.log(j ? `brain online (${j.model})` : 'brain offline'); }
      await new Promise((r) => setTimeout(r, 2000));
    }
  }

  async post(path, body) {
    const r = await fetch(this.url + path, { method: 'POST', body: JSON.stringify(body), signal: AbortSignal.timeout(30000) });
    const j = await r.json();
    if (!r.ok) throw new Error(`the local model gave an unusable answer: ${String(j.text ?? j.error).slice(0, 120)}`);
    return j;
  }

  // -> { intent: go_place | find_person | stand | sit | stop | none, place }
  command(text, places) { return this.post('/command', { text, places }); }
  // -> { choice: <one of options[].key>, why }
  decide(state) { return this.post('/decide', state); }
}
