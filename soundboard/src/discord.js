// Discord side: a bot that sits in the Activity's voice channel, feeds every member's voice to the mixer,
// and plays soundboard clips back into the channel.
import { PassThrough } from 'node:stream';
import { Client, Events, GatewayIntentBits } from 'discord.js';
import {
  joinVoiceChannel, createAudioPlayer, createAudioResource, entersState,
  EndBehaviorType, StreamType, VoiceConnectionStatus, NoSubscriberBehavior,
} from '@discordjs/voice';
import prism from 'prism-media';
import { FRAME, stereoToMono } from './mixer.js';

export class DiscordSide {
  constructor({ token, mixer, sounds, log }) {
    this.token = token;
    this.mixer = mixer;
    this.sounds = sounds;
    this.log = log;
    this.client = new Client({ intents: [GatewayIntentBits.Guilds, GatewayIntentBits.GuildVoiceStates, GatewayIntentBits.GuildExpressions] });
    this.conn = null;
    this.channelId = null;
    this.guildId = null;
    this.listening = new Map(); // userId -> opus stream
    this.speaking = new Set();
    this.player = createAudioPlayer({ behaviors: { noSubscriber: NoSubscriberBehavior.Play } });
    this.out = null; // PassThrough carrying the current clip burst to the channel
    this.player.on('error', (e) => this.log('player error', e.message));
    mixer.onChannel = (frame) => this.toChannel(frame);
  }

  async start() {
    this.client.on(Events.VoiceChannelEffectSend, (fx) => this.nativeSound(fx));
    this.client.on(Events.VoiceStateUpdate, (o, n) => {
      if (o.channelId === this.channelId && n.channelId !== this.channelId) this.forget(o.id);
    });
    const ready = new Promise((r) => this.client.once(Events.ClientReady, r));
    await this.client.login(this.token);
    await ready;
    this.log('discord bot ready as', this.client.user.tag);
  }

  // Is this user sitting in that voice channel? (The Activity is only usable from inside it.)
  async inChannel(guildId, channelId, userId) {
    const guild = await this.client.guilds.fetch(guildId);
    const vs = guild.voiceStates.cache.get(userId) ?? (await guild.voiceStates.fetch(userId).catch(() => null));
    return vs?.channelId === channelId;
  }

  async join(guildId, channelId) {
    if (this.conn && this.channelId === channelId) return;
    this.leave();
    const guild = await this.client.guilds.fetch(guildId);
    const conn = joinVoiceChannel({ guildId, channelId, adapterCreator: guild.voiceAdapterCreator, selfDeaf: false, selfMute: false });
    await entersState(conn, VoiceConnectionStatus.Ready, 20_000);
    this.conn = conn;
    this.guildId = guildId;
    this.channelId = channelId;
    conn.subscribe(this.player);
    conn.receiver.speaking.on('start', (id) => { this.speaking.add(id); this.listen(id); });
    conn.receiver.speaking.on('end', (id) => this.speaking.delete(id));
    conn.on(VoiceConnectionStatus.Destroyed, () => { if (this.conn === conn) this.conn = null; });
    this.log('joined voice channel', channelId);
    await this.loadGuildSounds(guild);
  }

  leave() {
    for (const id of [...this.listening.keys()]) this.forget(id);
    this.conn?.destroy();
    this.conn = null;
    this.channelId = this.guildId = null;
  }

  listen(userId) {
    if (this.listening.has(userId) || !this.conn) return;
    if (this.client.users.cache.get(userId)?.bot) return;
    const opus = this.conn.receiver.subscribe(userId, { end: { behavior: EndBehaviorType.Manual } });
    const dec = new prism.opus.Decoder({ rate: 48000, channels: 2, frameSize: FRAME });
    this.listening.set(userId, opus);
    opus.pipe(dec);
    dec.on('data', (pcm) => this.mixer.pushVoice(userId, stereoToMono(pcm)));
    const gone = () => this.forget(userId);
    opus.on('error', gone); opus.on('close', gone); dec.on('error', (e) => this.log('decode', userId, e.message));
  }

  forget(userId) {
    const s = this.listening.get(userId);
    if (!s) return;
    this.listening.delete(userId);
    this.speaking.delete(userId);
    s.destroy();
    this.mixer.dropVoice(userId);
  }

  async loadGuildSounds(guild) {
    try {
      const list = await guild.soundboardSounds.fetch();
      this.sounds.setDiscord([...list.values()].filter((s) => s.available).map((s) => ({
        id: s.soundId, name: s.name, emoji: s.emoji?.name ?? null, url: s.url,
      })));
      this.log('guild soundboard:', list.size, 'sounds');
    } catch (e) {
      this.log('guild soundboard not readable:', e.message);
    }
  }

  // A member pressed Discord's own soundboard in our channel: everyone already heard it, so robot only.
  async nativeSound(fx) {
    if (!fx.soundId || fx.channelId !== this.channelId) return;
    const id = 'discord:' + fx.soundId;
    if (!this.sounds.items.has(id)) {
      this.sounds.items.set(id, { id, name: String(fx.soundId), emoji: null, source: 'discord', src: `https://cdn.discordapp.com/soundboard-sounds/${fx.soundId}` });
    }
    try {
      this.mixer.playClip(await this.sounds.pcm(id), false);
      this.log('native soundboard', fx.soundId, 'by', fx.userId);
    } catch (e) {
      this.log('native soundboard failed', e.message);
    }
  }

  // Clip audio back into the channel: one raw-PCM resource per burst of clips.
  toChannel(frame) {
    if (!frame) {
      if (this.out) { this.out.end(); this.out = null; }
      return;
    }
    if (!this.conn) return;
    if (!this.out) {
      this.out = new PassThrough();
      this.player.play(createAudioResource(this.out, { inputType: StreamType.Raw }));
    }
    const st = Buffer.allocUnsafe(FRAME * 4);
    for (let i = 0; i < FRAME; i++) { st.writeInt16LE(frame[i], i * 4); st.writeInt16LE(frame[i], i * 4 + 2); }
    this.out.write(st);
  }

  // Everyone in the voice channel except bots: [{ id, name, avatar, speaking }]
  members() {
    const guild = this.client.guilds.cache.get(this.guildId);
    if (!guild || !this.channelId) return [];
    const out = [];
    for (const vs of guild.voiceStates.cache.values()) {
      if (vs.channelId !== this.channelId || vs.member?.user.bot) continue;
      out.push({
        id: vs.id,
        name: vs.member?.displayName ?? this.client.users.cache.get(vs.id)?.username ?? vs.id,
        avatar: vs.member?.displayAvatarURL({ extension: 'png', size: 64 }) ?? null,
        speaking: this.speaking.has(vs.id),
      });
    }
    return out;
  }
}
