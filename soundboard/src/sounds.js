// Soundboard clips: files in sounds/ plus the guild's own Discord soundboard. Decoded once to 48 kHz mono s16.
import { spawn } from 'node:child_process';
import { readdir, writeFile, unlink } from 'node:fs/promises';
import path from 'node:path';

const EXT = new Set(['.mp3', '.wav', '.ogg', '.m4a', '.flac', '.opus', '.aac']);

export class Sounds {
  constructor(dir) {
    this.dir = dir;
    this.items = new Map(); // id -> { id, name, emoji, source: 'file'|'discord', src, pcm? }
  }

  async loadFiles() {
    for (const f of (await readdir(this.dir)).sort()) {
      if (!EXT.has(path.extname(f).toLowerCase())) continue;
      const id = 'file:' + f;
      this.items.set(id, { id, name: path.basename(f, path.extname(f)), emoji: null, source: 'file', src: path.join(this.dir, f) });
    }
  }

  setDiscord(list) {
    for (const k of [...this.items.keys()]) if (k.startsWith('discord:')) this.items.delete(k);
    for (const s of list) {
      const id = 'discord:' + s.id;
      this.items.set(id, { id, name: s.name, emoji: s.emoji, source: 'discord', src: s.url });
    }
  }

  // A participant's upload: keep it only if ffmpeg can decode it and it is a short clip.
  async addUpload(name, data, maxSeconds) {
    const ext = path.extname(name).toLowerCase();
    if (!EXT.has(ext)) throw new Error('Not an audio file type I can play.');
    const stem = path.basename(name, ext).replace(/[^\p{L}\p{N} _-]/gu, '').trim().slice(0, 40) || 'sound';
    let base = stem;
    for (let n = 2; this.items.has('file:' + base + ext); n++) base = `${stem} ${n}`; // never overwrite a sound
    const file = path.join(this.dir, base + ext);
    await writeFile(file, data);
    try {
      const pcm = await decode(file);
      if (pcm.length > maxSeconds * 48000) throw new Error(`Longer than ${maxSeconds} s.`);
      const id = 'file:' + base + ext;
      this.items.set(id, { id, name: base, emoji: null, source: 'file', src: file, pcm: Promise.resolve(pcm) });
      return id;
    } catch (e) {
      await unlink(file).catch(() => {});
      throw e;
    }
  }

  list() {
    return [...this.items.values()].map(({ id, name, emoji, source }) => ({ id, name, emoji, source }));
  }

  async pcm(id) {
    const it = this.items.get(id);
    if (!it) throw new Error('unknown sound ' + id);
    it.pcm ??= decode(it.src);
    return it.pcm;
  }
}

function decode(src) {
  return new Promise((resolve, reject) => {
    const ff = spawn('ffmpeg', ['-v', 'error', '-i', src, '-f', 's16le', '-ac', '1', '-ar', '48000', 'pipe:1'], { stdio: ['ignore', 'pipe', 'pipe'] });
    const chunks = [];
    let err = '';
    ff.stdout.on('data', (d) => chunks.push(d));
    ff.stderr.on('data', (d) => (err += d));
    ff.on('error', reject);
    ff.on('close', (code) => {
      if (code !== 0) return reject(new Error('ffmpeg: ' + err.trim()));
      const b = Buffer.concat(chunks);
      resolve(new Int16Array(b.buffer, b.byteOffset, b.length >> 1).slice());
    });
  });
}
