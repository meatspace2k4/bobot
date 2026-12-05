# Beni Soundboard

A Discord Activity that talks through Beni. Everyone in the voice channel is heard from Beni's speaker,
soundboard buttons play through Beni and back into the channel, and the Activity drives Beni: tap a spot
on its camera picture to send it there, tap a person to go to them, or have it search the room for someone.

```
Discord voice channel ──(bot receives each member)──┐
Activity soundboard buttons ──(clips)───────────────┼─▶ mixer ─▶ Opus 48 kHz mono ─▶ Beni speaker
Discord's own soundboard (effect events) ───────────┘        └─▶ clips back into the channel
Activity picture / buttons ─▶ server ─▶ beni-daemon ─▶ Beni (official LAN SDK session)
camera pictures + pose ─▶ mapper (depth model) ─▶ floor map, routes, places not yet seen
```

The robot link is the open-source `oh-my-beni` daemon (`../third_party/oh-my-beni`), which implements the
official SDK transport. `patches/oh-my-beni-mission-request-fields.patch` is applied to that checkout:
without it the daemon sends mode switches with no fields, so Spotlight never engages.

## Try it without a robot or Discord

```bash
./start.sh mock
```

Open http://127.0.0.1:8811. The mock robot has no camera picture (so the map stays empty), but it
reports one person and simulates driving.

## Real setup

1. **Beni**: in the Mondo app, Firmware Center → Device Information → tap the robot card 5 times →
   Device Management → SDK Settings → Generate Credentials → put Beni on the home Wi-Fi → enable SDK →
   Copy. Save the JSON as `secrets/beni_pairing.json`. This Mac must be on the same network.
2. **Discord application** (discord.com/developers):
   - Activities: enable. OAuth2: add a redirect URI (`https://127.0.0.1` is enough; it is never visited).
   - Bot: create a token; invite it to the server with Connect, Speak and View Channel.
   - Copy `.env.example` to `.env` and fill in the three values.
3. Start it and map the Activity to the printed tunnel address:

```bash
./start.sh
```

   In the developer portal, Activities → URL Mappings → `/` → the `…trycloudflare.com` host it prints
   (no `https://`). The address changes on every start unless you use a named tunnel.
4. Join a voice channel, launch the Activity. The bot joins the same channel on its own.

## Using it

- **Tap the floor** in the picture: Beni drives to that spot and stops. The spot comes from the mapper's
  depth for that pixel, or from the lens height and head tilt when the mapper has no floor there. With a
  map, the route goes around what the map shows as occupied; Beni also stops if its own obstacle sensor
  reads under 50 cm.
- **Tap above the floor**: Beni turns to face that direction.
- **Tap a person** (boxes come from Beni's own detector): Beni goes to them and stops `APPROACH_DIST`
  metres away (default 1.0), head staying on them.
- **Find a person**: Beni stands, sweeps its head all the way round, and if nobody is seen drives to the
  nearest edge of the unmapped area and sweeps again. When someone is seen it goes to them as above.
- **Map**: floor seen so far (free / occupied), Beni's trail, its route, people, and where the camera points.
  Position is the daemon's wheel-encoder + IMU odometry; there is no visual correction of it.
- **Sounds**: files in `sounds/`, the server's own Discord soundboard, and anything added with
  *Add a sound* (up to 5 MB / 20 s). Everyone in the Activity sees the same board.
- **Through Beni**: overall volume, sounds volume, and a volume and mute for each voice. The ring on an
  avatar shows who is speaking.
- **Reactions**: nod, shake head, wiggle, curious, bark, chirp.
- **Stop**: neutral sticks, back to Manual, clips cut.

`DRIVE_CAP` in `.env` sets the stick fraction used for driving (default 0.5).

## Camera calibration

`mapper/camera.json` holds the picture's field of view (87.3° across), estimated by Depth Anything 3
from a recording of this Beni's app video. If the SDK picture is cropped differently, redo it from a few
SDK frames:

```bash
PYTHONPATH=../third_party/depth-anything-3/src ../.venv-perc/bin/python mapper/calibrate.py --write frame1.jpg frame2.jpg
```

Camera tilt comes from the head IMU (`gimbal_imu` in `sdk_sensor_batch`), lens height from the daemon.

## Ports

| port | what |
|---|---|
| 8767 | beni-daemon (`DAEMON_PORT`) |
| 8811 | this server, localhost only (`PORT`) |
| 8812 | mapper |

## Files

| file | what |
|---|---|
| `src/main.js` | HTTP + WebSocket server for the Activity, sign-in, taps, shared state |
| `src/discord.js` | bot: voice receive, clip playback into the channel, guild soundboard, who is speaking |
| `src/mixer.js` | 20 ms mixer with per-voice, sounds and overall volume |
| `src/sounds.js` | sound files, Discord soundboard sounds, uploads |
| `src/beni.js` | daemon client: speaker audio, video, pose, targets, motion |
| `src/nav.js` | picture point → floor point, drive-to-point |
| `src/find.js` | find-a-person: stand, sweep, explore, approach, stop beside |
| `src/mapper.js` | client for the mapper |
| `mapper/mapper.py` | depth model → floor map, routes, unexplored edges |
| `mapper/calibrate.py` | field of view from the depth model's camera estimate |
| `web/` | Activity front end (`npm run build` bundles `web/app.js`) |
