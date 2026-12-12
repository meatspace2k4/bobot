#!/usr/bin/env python3
"""Lines of x5emu's run logs by number, and the references the viewer's copy button makes to them.

The viewer's console and faults tabs follow run/uart0.log (the board's serial console). Their copy button (the two
pages, top right of the tab) puts on the clipboard not the lines but a reference to them:
    [uart0.log lines 18234-18270]            the rows selected, or else the rows in view
    [uart0.log lines 120, 4410, 9001-9003]   rows that are not one run (the faults tab's events)
This prints the lines a reference names, cleaned as the viewer shows them:
    python3 tools/sim/loglines.py '[uart0.log lines 18234-18270]'
    python3 tools/sim/loglines.py uart0.log 18234-18270
Line N is the file's N-th line ending in a line feed, the line `sed -n Np` prints. A carriage return inside a line
(a line drawn over itself on the console) does not start a new number: its parts are printed one under the other.
The run directory is $X5_RUN, else ~/Developer/beni-re/x5emu/run. A board restart starts uart0.log again: a
reference made before it names lines of a file that is gone, and lines past the file's end are reported missing."""
import os, re, sys

ANSI = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")
CONTROL = re.compile(r"[\x00-\x08\x0b-\x1f\x7f  ]")
KMSG_ESCAPE = re.compile(r"(?:\\x[0-9a-fA-F]{2})+")
REF = re.compile(r"\[([\w.-]+) lines? ([\d ,\-]+)\]")


def kmsg_text(line):
    """A kernel log line as its writer wrote it: the kernel spells out every byte of a /dev/kmsg record outside
    printable ASCII as \\xNN text, colour codes and UTF-8 alike (`\\x1b[2m`, `\\xe5\\xa4\\xb1`). Those runs back to bytes,
    read as UTF-8."""
    return KMSG_ESCAPE.sub(lambda m: bytes.fromhex(m.group(0).replace("\\x", "")).decode("utf-8", "replace"), line)


def clean(line):
    """A line of terminal output as plain text: the kernel's spelled-out bytes decoded, colour codes and control
    characters out, tabs as spaces. (A control character left in, a carriage return for one, is drawn as a line break
    and runs the text out of its row.)"""
    return CONTROL.sub("", ANSI.sub("", kmsg_text(line))).replace("\t", "    ").rstrip()


def parts(line):
    """A numbered line's bytes (no line feed) -> the pieces its carriage returns cut it into, as text."""
    return line.decode("utf-8", "replace").rstrip("\r").split("\r")


def run_dir():
    return os.environ.get("X5_RUN") or os.path.expanduser("~/Developer/beni-re/x5emu/run")


def ranges(numbers):
    """Line numbers -> '3-5, 9' (sorted, runs joined)."""
    out, ns = [], sorted(set(numbers))
    for n in ns:
        if out and n == out[-1][1] + 1:
            out[-1][1] = n
        else:
            out.append([n, n])
    return ", ".join(f"{a}" if a == b else f"{a}-{b}" for a, b in out)


def reference(name, numbers):
    """The clipboard's text for lines of a run log, or None for no lines."""
    return f"[{name} lines {ranges(numbers)}]" if numbers else None


def numbers_of(spec):
    """'3-5, 9' -> [3, 4, 5, 9]."""
    out = []
    for part in spec.replace(" ", "").split(","):
        if part:
            a, _, b = part.partition("-")
            out += range(int(a), int(b or a) + 1)
    return out


def read(path, numbers):
    """{number: bytes of that line} for the numbers the file has; one pass over it, stopping after the last."""
    want, got, last = set(numbers), {}, max(numbers, default=0)
    with open(path, "rb") as f:
        for n, line in enumerate(f, 1):
            if n in want and line.endswith(b"\n"):
                got[n] = line[:-1]
            if n >= last:
                break
    return got


def show(name, numbers, run=None, out=sys.stdout):
    path = os.path.join(run or run_dir(), os.path.basename(name))
    got = read(path, numbers)
    for n in sorted(set(numbers)):
        if n not in got:
            out.write(f"{n}: (missing: {name} has no line {n}; the board restarted since, or it is not written yet)\n")
            continue
        for i, p in enumerate(parts(got[n])):
            out.write(f"{n if i == 0 else ' ' * len(str(n))}: {clean(p)}\n")


def main(argv):
    text = " ".join(argv)
    refs = REF.findall(text)
    if not refs and len(argv) >= 2:
        refs = [(argv[0], " ".join(argv[1:]))]
    if not refs:
        sys.exit(__doc__)
    for name, spec in refs:
        show(name, numbers_of(spec))


if __name__ == "__main__":
    main(sys.argv[1:])
