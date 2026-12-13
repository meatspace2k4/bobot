# Board scene reference

**Launch** every long-lived process with `~/bobot/tools/term.sh "CMD"`, and nothing else.

**Start**, in order, verbatim. Skip a step only if its process is already running (`ps -ax -o pid,command | grep "[n]ame"`).
| # | Command |
|---|---|
| 1 | `~/bobot/tools/term.sh "cd ~/Developer/beni-re/x5emu && python3 lab/optee_model.py --sock run/secure.sock > run/optee_model.out 2>&1"` |
| 2 | `~/bobot/tools/term.sh "cd ~/Developer/beni-re/x5emu && python3 lab/a350dev.py >> run/a350dev.log 2>&1"` |
| 3 | `~/bobot/tools/term.sh "cd ~/Developer/beni-re/x5emu && LAB_UARTS=1 LAB_A350=1 TRACE= sh boot.sh -accel hvf -cpu host > run/qemu.out 2>&1"` |
| 4 | `~/bobot/tools/term.sh "sh ~/bobot/tools/sim/board.command"` |

**Stop:** `sh ~/Developer/beni-re/x5emu/lab/stop_board.sh`. Never `pkill qemu`.

**Stand:** `cd ~/Developer/beni-re/x5emu && python3 lab/applink.py --stand`, or the sim's Beni menu → Stand.

**Rules**
- Don't edit the commands, `term.sh` or any launcher. If a launch fails, report the error and ask.
- Everything must run at nice 0 (`ps -ax -o pid,nice,command`). The sim refuses to start at nice 5.
- The A350 camera board runs on the Pi (`aircheck-pi.local`). Write no logs to its SD card.

**Healthy when**
- `/tmp/beni_sim.log` has `[imu] streaming body motion`.
- md_control `reset_verify` shows `grav_z` changing, not always -1.000.

**Read:** `cd ~/Developer/beni-re/x5emu && python3 con.py 'CMD' 60`.
- Faults: `/blackbox/log/sortie_latest/hms/events.log`
- Log: `/blackbox/log/sortie_latest/system/usr/message`

**Log lines by reference:** in the viewer's console, emulator or faults tab, drag over rows to select them, then click "⧉ copy" (top right). With nothing selected it copies the rows in view. The clipboard gets only a reference, e.g. `[uart0.log lines 18234-18270]`, not the lines. To read them: `python3 tools/sim/loglines.py '[uart0.log lines 18234-18270]'`. Line N is the file's N-th line, as `sed -n Np` counts. A board restart starts `uart0.log` again, which invalidates older references.
