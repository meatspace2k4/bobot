# Board scene: X5 board + A350 + sim

Read this before you start, stop or debug the board or the sim. Do not work out the launch from scripts or old transcripts.

## Start, in this order
Run each long-lived process in Terminal, never from your own shell. Use ONE Terminal window: never open a new window or tab per launch (no `open -a Terminal x.command`, no `do script` without a window). List windows first (`osascript -e 'tell application "Terminal" to get {id, busy of selected tab} of windows'`), then run the command in an idle window's live shell: `osascript -e 'tell application "Terminal" to do script "CMD" in selected tab of window id N'`. Only if no window has a live shell, open exactly one.
1. `cd ~/Developer/beni-re/x5emu && python3 lab/optee_model.py --sock run/secure.sock`
2. `cd ~/Developer/beni-re/x5emu && python3 lab/a350dev.py`
3. `cd ~/Developer/beni-re/x5emu && LAB_UARTS=1 LAB_A350=1 TRACE= sh boot.sh -accel hvf -cpu host`
4. `open -a Terminal ~/bobot/tools/sim/board.command` (sim log: /tmp/beni_sim.log)

## Rules
- Boot QEMU only through `boot.sh`. It sets `X5_SPI_DIR=run`, `X5_SECURE_SOCK`, `X5_WLAN_SOCK`. Without `X5_SPI_DIR` the IMUs read a flat 1 g with no rotation and the robot falls on every stand.
- Always pass `-accel hvf -cpu host`. Without it QEMU runs under TCG and the kernel boot-loops.
- Stop the board with `lab/stop_board.sh`, never a bare pkill.
- The A350 camera board runs on the Pi (`aircheck-pi.local`, units `a350-cable`, `a350-board`), not in a VM. Never log to the Pi's SD card.
- Stand the robot as the app does: `python3 lab/applink.py --stand`, or the sim's Beni → Stand. Never force a stand from the sim.
- Check that the board feels the body: /tmp/beni_sim.log shows `[imu] streaming body motion`, and md_control's `reset_verify` lines show `grav_z` moving off exactly -1.000.
- Keep the BMI270 SPI controllers and the GPIO banks in x5emu's x5_lz110.c under the BQL. Off it the IMU's interrupt threads took 31% CPU each, md_control fell to 260 Hz and the robot moved in jerks and fell.
- The board link's clock line steps the body under md_control's command before answering it. Answering first fed md_control states a period old and the robot went over standing up.
- Measure a change to the robot's control path before and after, on the robot's own log (md_control's robot_control/perf rate, reset_verify), before committing it.
- Before changing anything, read `git log` and `git status`/`git diff` in ~/bobot (branch twin-camera) and in ~/Developer/beni-re/x5emu. Other sessions leave uncommitted work in both.

## Wiring: every link between the board and the programs around it
All sockets are in ~/Developer/beni-re/x5emu/run/. If something on the robot "doesn't work", first check its link is up. A socket file can be left over from an earlier boot and mean nothing.

| Socket | Listens | Connects | Carries | Without it |
|---|---|---|---|---|
| secure.sock | lab/optee_model.py | QEMU (`X5_SECURE_SOCK`) | OP-TEE SMCs | boot.sh refuses to boot; AVB fails every slot |
| uart2/3.sock | QEMU (`LAB_UARTS=1`) | sim board link | right/left leg ESCs (ttyS2/ttyS3) | MotorOffline |
| uart4.sock | QEMU | sim board link | head gimbal ESC (ttyS4) | gimbal offline |
| uart6.sock | QEMU | sim board link | PMU and battery (ttyS6) | no battery, no power button |
| uart7.sock | QEMU | sim board link | UWB module and remote (ttyS7) | RcLost |
| uart1.sock | QEMU | lab/aicbt.py (started by boot.sh) | Bluetooth controller | no BLE pairing |
| imu.sock | QEMU (`X5_SPI_DIR`) | sim board link | body motion into the BMI270 IMUs | IMUs read flat 1 g: robot falls on every stand |
| spi5.sock | QEMU (`X5_SPI_DIR`) | sim board link | eye LEDs | eyes dark in the sim |
| i2s0.sock | QEMU (`X5_SPI_DIR`) | sim board link | speaker | no sound |
| wlan.sock | QEMU (`X5_WLAN_SOCK`) | lab/wlan_sta.py, lab/applink.py | Wi-Fi station on the robot's AP | no app link: Stand does nothing |
| a350.sock | QEMU (`LAB_A350=1`) | lab/a350dev.py | USB to the A350 camera board (Pi) | no camera, no VIO |
| button.sock | sim board link | lab/blepair.py, viewer | battery button presses | no pairing, no power-on |
| rcpair.sock | sim board link | viewer/tools | remote's pair key | remote not paired |
| mon.sock | QEMU | lab/mon.py | QEMU monitor | — |

Console: `python3 con.py 'CMD' TIMEOUT` (uart0). Robot logs: /blackbox/log/sortie_latest/system/usr/message, fault events: /blackbox/log/sortie_latest/hms/events.log.
