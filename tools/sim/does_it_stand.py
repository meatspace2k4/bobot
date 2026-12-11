"""Does the robot stand up? YES or NO, from the robot's own verdict on its last stand attempt.

  python3 tools/sim/does_it_stand.py          (board and sim running, after a stand press: F11)

YES: the firmware's stand check passed ([reset_verify] ... failed=0), it went on to balance
(mode: JointPosCtrl -> NetControl) and has not reported a fall or a failed stand since.
NO: anything else, with the firmware's line that says why. Exit status 0 for YES, 1 for NO."""
import os, re, subprocess, sys

X5EMU = os.environ.get("BENI_X5EMU", os.path.expanduser("~/Developer/beni-re/x5emu"))
GREP = ("d=$(ls -dt /blackbox/log/sortie_* | head -1); grep -a -E "
        "'reset_verify\\]|robot_control/fsm\\] mode:|pnc_fall|joint_reset_verification_failed' "
        "$d/system/usr/message | tail -12 | cut -c1-260 | sed 's/^/ZZ /'")


def verdict(lines):
    """(stands, why) from the robot's log lines about standing, oldest first."""
    stood, why = False, "no stand attempt in the robot's log"
    for l in lines:
        if "reset_verify]" in l:
            ok = "failed=0" in l
            stood, why = (stood if ok else False), l if not ok else why
        elif "-> NetControl" in l:
            stood, why = True, l
        elif "fsm] mode:" in l or "ASSERT" in l and ("pnc_fall" in l or "verification_failed" in l):
            stood, why = False, l
    return stood, why.strip()[-150:]


if __name__ == "__main__":
    out = subprocess.run([sys.executable, "con.py", GREP], cwd=X5EMU, capture_output=True, text=True, timeout=90).stdout
    stands, why = verdict(re.findall(r"ZZ (.*)", out))
    print("YES" if stands else "NO", "-", why)
    sys.exit(0 if stands else 1)
