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

## Who decides what

| part | runs | decides |
|---|---|---|
| mapper (`mapper/mapper.py`) | this Mac, Depth Anything 3 | the occupancy map, the route, and the heading to drive right now |
| brain (`brain/brain.py`) | this Mac, Qwen2.5 3B (MLX) | what a typed command asks for; where to look next, picked from options the server lays out |
| Jev (`src/jev.js`) | api.typesafe.ai | reads of each camera picture as levels: how close the thing ahead / left / right is, an object on the floor, which room, a person |
| code | this server | what to do with those: `reflex()` in `src/jev.js` slows, stops or veers the drive; `src/find.js` runs the errand |
| Beni's firmware | the robot | person boxes, tracking, distance to the tracked person |

Jev needs `TYPESAFE_API_KEY` in `.env` (console.typesafe.ai/keys). Camera pictures are sent to TypeSafe
while Beni is standing and someone has the Activity open. Without the key nothing is sent, the page says
so, driving has no Jev reflex and rooms are never recognised, so "go to the kitchen" explores without end.

## Try it without a robot or Discord

```bash
./start.sh sim
```

Open http://127.0.0.1:8811. This is the MuJoCo bench Beni (`../tools/sim`, open-beni policy) in a room
with furniture and a person behind a partition (`sim/sim_robot.py`). It answers the same calls as
beni-daemon, so the picture, the map, taps, typed commands and the person search all run. Its pose is
the simulator's true pose and its person boxes come from geometry, not a detector.

```bash
./start.sh mock
```

The daemon's own mock robot: no camera picture (so no map), one fake person, simulated driving.

## The real room, and the real Beni through the Pi bridge

```bash
./start.sh bridge
```

The Pi joins Beni's Wi-Fi and runs the bridge (`tools/pi/beni_bridge.py`); `bridge/bridge_robot.py` answers the
daemon's calls on top of it. The bridge carries sticks and video only, so the pose is worked out from the camera
(floor points followed from picture to picture; it starts when Beni stands), the lens height is a number, and
there is no range sensor, person detector, speaker or battery reading. The mapper keeps the room's map in
`maps/real.json` (also with `./start.sh` on the SDK).

```bash
./start.sh twin                    # the soundboard sim, in the room built from maps/real.json
./start.sh bench [maps/real.json]  # the bridge path with the bench simulator (tools/sim/beni_sim.py) as Beni
```

Tests:

```bash
npm test                                   # unit: camera odometry, sticks, map file, map-built room
./start.sh bench > log &  python3 tests/bench_drive.py log     # camera pose against the bench simulator's truth
./start.sh sim &  node tests/sim_drive.mjs '[[1.5,0.5],[4,1.5],[0,0]]'   # drives; reports what Beni touched
```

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

- **Tell Beni what to do**: type "go to the kitchen", "find someone", "sit down", "stop". The local model
  turns the sentence into a command. For a place, Beni drives to where Jev recognised that room; if it has
  not seen it yet it explores until it does.
- **Tap the floor** in the picture: Beni drives to that spot and stops. While it drives, the planner is
  asked several times a second which heading to follow, on a map that keeps updating as Beni moves. Beni
  only drives over floor the map has seen: when the map does not reach the spot yet, the route ends at the
  mapped place nearest it and carries on as the pictures from there extend the map. The reading of Beni's
  own obstacle sensor goes into the map too, so the route turns away from what it measures.
- **Tap the map**: the same, to that point on the map.
- **Tap above the floor**: Beni turns to face that direction.
- **Tap a person** (boxes come from Beni's own detector): Beni goes to them and stops `APPROACH_DIST`
  metres away (default 1.8, the firmware's own Follow distance), head staying on them and the camera
  tilted up so their head, not their feet, is in the picture.
- **Find a person**: Beni stands; the local model picks which opening the camera has not looked into yet
  (since this search began) to drive to, or a turn, one pick at a time, each shown in the Activity feed
  with its reason. When Beni's detector sees someone it goes to them as above.
- **Map**: free and occupied floor, Beni's trail, its route, people, recognised rooms, and where the
  camera points. Distances come from the floor: lens height and head tilt fix how far away every floor
  pixel is, the depth model says which pixels are floor (surfaces facing up), and where the floor ends
  something stands. A picture is carried into the map to about 2.3 m, where one picture row of floor is
  one map cell deep. Each cell gets one vote per picture.
  Position is the daemon's wheel-encoder + IMU odometry; there is no visual correction of it.
- **What Beni reads**: Jev's levels for the current picture and its answer time.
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
| 8813 | brain (needs `../.venv-brain` with `mlx-lm`) |

## Files

| file | what |
|---|---|
| `src/main.js` | HTTP + WebSocket server for the Activity, sign-in, taps, shared state |
| `src/discord.js` | bot: voice receive, clip playback into the channel, guild soundboard, who is speaking |
| `src/mixer.js` | 20 ms mixer with per-voice, sounds and overall volume |
| `src/sounds.js` | sound files, Discord soundboard sounds, uploads |
| `src/beni.js` | daemon client: speaker audio, video, pose, targets, motion |
| `src/nav.js` | picture point → floor point; follows the planner's heading to a destination |
| `src/find.js` | the agent: person or place goal, options for the local model, approach |
| `src/jev.js` | Jev questions, the decision table for driving, recognised rooms |
| `src/brain.js`, `brain/brain.py` | the local model: commands and next-step picks |
| `src/mapper.js` | client for the mapper |
| `mapper/mapper.py` | depth model → occupancy map, headings, unexplored edges |
| `sim/sim_robot.py` | MuJoCo Beni in a room, behind the daemon's HTTP calls |
| `mapper/calibrate.py` | field of view from the depth model's camera estimate |
| `web/` | Activity front end (`npm run build` bundles `web/app.js`) |
