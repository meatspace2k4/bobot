"""The board's logs on this machine when the board runs on another one (X5_HOST).

The viewer's console, faults, emulator and wifi tabs read files of x5emu's run directory: uart0.log, qemu.out,
wlan.log. With the board on another machine those files are there, not here, and the tabs stay empty. x5emu's
lab/netsock.py offers each file on the network; this keeps the same file here, byte for byte, in this machine's run
directory, so the tabs work unchanged and a line number here is the line number there (the copy button's
references name the same lines on both machines).

Each file: its own connection; the whole file from its start, then what is appended as it is written; started again
from nothing when the board's is (a board restart). Records from the other end: b"D" + u32 LE length + bytes, b"T".
Nothing here is in the board's timing path. Works the same on Windows and macOS.
"""
import os
import socket
import threading
import time

LOGS = {"uart0.log": 51170, "qemu.out": 51171, "wlan.log": 51172}      # as x5emu lab/netsock.py LOGS


def _need(c, n):
    b = bytearray()
    while len(b) < n:
        d = c.recv(n - len(b))
        if not d:
            raise EOFError
        b += d
    return bytes(b)


def _mirror(host, name, port, run, note):
    path, said = os.path.join(run, name), False
    while True:
        try:
            c = socket.create_connection((host, port), timeout=5)
            c.settimeout(None)
            os.makedirs(run, exist_ok=True)
            with open(path, "wb") as f:              # from nothing: the other end sends the file from its start
                if not said:
                    said = True
                    note(f"[logs] {name}: mirrored from {host}:{port}")
                while True:
                    kind = _need(c, 1)
                    if kind == b"T":
                        f.seek(0)
                        f.truncate()
                    elif kind == b"D":
                        f.write(_need(c, int.from_bytes(_need(c, 4), "little")))
                    else:
                        raise EOFError
                    f.flush()
        except (OSError, EOFError):
            pass
        time.sleep(2)                                # the other end is not there (yet, or any more): tried again


def start(run, note=print):
    """Mirror the board's logs into `run` if the board is on another machine. Returns the host, or None."""
    host = os.environ.get("X5_HOST")
    if not host:
        return None
    for name, port in LOGS.items():
        threading.Thread(target=_mirror, args=(host, name, port, run, note), daemon=True).start()
    return host
