# Board scene: X5 board (QEMU) + A350 camera board (Pi) + MuJoCo sim

Read this whole file before you start, stop, restart or debug the board or the sim.

## How to start a long-lived process
ALWAYS: `~/bobot/tools/term.sh "COMMAND"`
It runs COMMAND in the background of one Terminal tab named "beni", shared by every launch.
NEVER: `open -a Terminal`, a `.command` file, `osascript ... do script`, or `&`/`nohup` in your own shell.
Why: each of those opens another Terminal window, or puts the process in your app's scheduling group. The user forbids both.

## How to start the board scene
Run these four commands, in this order, exactly as written:
1. `~/bobot/tools/term.sh "cd ~/Developer/beni-re/x5emu && python3 lab/optee_model.py --sock run/secure.sock > run/optee_model.out 2>&1"`
2. `~/bobot/tools/term.sh "cd ~/Developer/beni-re/x5emu && python3 lab/a350dev.py >> run/a350dev.log 2>&1"`
3. `~/bobot/tools/term.sh "cd ~/Developer/beni-re/x5emu && LAB_UARTS=1 LAB_A350=1 TRACE= sh boot.sh -accel hvf -cpu host > run/qemu.out 2>&1"`
4. `~/bobot/tools/term.sh "sh ~/bobot/tools/sim/board.command"`

Do not write your own launcher. Do not change these commands.

## How to stop the board
`sh ~/Developer/beni-re/x5emu/lab/stop_board.sh`. Never `pkill qemu`: it corrupts /blackbox.

## Facts you will otherwise get wrong
- QEMU must be started by `boot.sh`. `boot.sh` sets `X5_SPI_DIR=run`. Without `X5_SPI_DIR`, the IMUs get no body motion, read a flat 1 g, and the robot falls on every stand.
- QEMU must get `-accel hvf -cpu host`. Without it the kernel boot-loops.
- The A350 camera board runs on the Pi (`aircheck-pi.local`), not in a VM. Never write logs to the Pi's SD card.
- To stand the robot, run `cd ~/Developer/beni-re/x5emu && python3 lab/applink.py --stand`, or use the sim's Beni menu → Stand. Never make the sim stand the robot itself.
- Other sessions leave uncommitted work. Before changing anything, run `git log`, `git status` and `git diff` in ~/bobot (branch twin-camera) and in ~/Developer/beni-re/x5emu.

## How to check the scene is working
- `/tmp/beni_sim.log` contains `[imu] streaming body motion`. If not, the board was started without `boot.sh`.
- md_control's `reset_verify` lines show `grav_z` changing. If it is always exactly -1.000, the IMU gets no motion.
- Read the robot: `cd ~/Developer/beni-re/x5emu && python3 con.py 'COMMAND' 60`. Log: `/blackbox/log/sortie_latest/system/usr/message`. Faults: `/blackbox/log/sortie_latest/hms/events.log`. Read the faults first when something fails.
- Find a process: `ps -ax -o pid,command | grep "[l]ab/a350dev.py"`. Plain `pgrep -f` also matches your own shell.

## What each socket in ~/Developer/beni-re/x5emu/run/ does
A socket file left over from an earlier boot proves nothing. If a symptom matches a row, check that link first.
| Socket | Carries | Symptom when missing |
|---|---|---|
| secure.sock | OP-TEE | board does not boot |
| uart2.sock, uart3.sock, uart4.sock | leg and head motor controllers | MotorOffline |
| uart6.sock | PMU and battery | no power, no battery |
| uart7.sock | UWB module and remote | RcLost |
| imu.sock | body motion into the IMUs | robot falls on every stand |
| spi5.sock, i2s0.sock | eyes, speaker | eyes dark, no sound |
| wlan.sock | app Wi-Fi | Stand does nothing |
| a350.sock | camera board | no camera, no VIO |
