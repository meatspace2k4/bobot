#!/usr/bin/env python3
"""Byte layout of a firmware bus topic, found with the firmware's own md_busmon: publish a frame with one byte set
and read how md_busmon decodes it.  layout.py <topic> [...]  ->  /opt/beni/layout/<topic>.json"""
import json, subprocess, sys, os, time, threading, queue
RUN = ["/opt/beni/run.sh", "/md/bin/md_busmon"]

def flat(o, p=""):
    out = {}
    if isinstance(o, dict):
        for k, v in o.items():
            out.update(flat(v, f"{p}.{k}" if p else k))
    elif isinstance(o, list):
        for i, v in enumerate(o):
            out.update(flat(v, f"{p}[{i}]"))
    else:
        out[p] = o
    return out

def main(topic):
    sch = json.loads(subprocess.run(RUN + ["--json", "schema", "show", topic], capture_output=True, text=True).stdout)["data"]
    n = sch["raw_size"]
    # md_busmon only writes each line at once to a terminal, so it gets one
    import pty
    mfd, sfd = pty.openpty()
    dec = subprocess.Popen(RUN + ["--json", "--no-color", "topic", "decode", "-t", topic, "--decode-rate", "1000"],
                           stdout=sfd, stderr=subprocess.DEVNULL)
    os.close(sfd)
    pub = subprocess.Popen(RUN + ["topic", "publish", "-t", topic, "--stdin-hex"], stdin=subprocess.PIPE,
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, text=True)
    q = queue.Queue()
    def rd():
        buf = b""
        while True:
            try:
                c = os.read(mfd, 65536)
            except OSError:
                return
            if not c:
                return
            buf += c
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                line = line.strip()
                if line.startswith(b"{"):
                    q.put(line.decode())
    threading.Thread(target=rd, daemon=True).start()
    time.sleep(1.5)
    def probe(frame):
        while not q.empty():
            q.get()
        pub.stdin.write(frame.hex() + "\n")
        pub.stdin.flush()
        try:
            return flat(json.loads(q.get(timeout=3))["data"]["decoded"]["fields"])
        except queue.Empty:
            return None
    base = probe(bytes(n))
    if base is None:
        sys.exit(f"{topic}: no decode of the zero frame")
    hits = {}
    for o in range(n):
        f = bytearray(n)
        f[o] = 1
        d = probe(bytes(f))
        if d is None:
            print("no decode at", o, file=sys.stderr)
            continue
        for k, v in d.items():
            if base.get(k) != v:
                hits.setdefault(k, []).append((o, v))
    out = []
    for k, hv in hits.items():
        offs = [o for o, _ in hv]
        out.append({"path": k, "off": min(offs), "size": max(offs) - min(offs) + 1, "sample": hv[0][1]})
    out.sort(key=lambda e: e["off"])
    os.makedirs("/opt/beni/layout", exist_ok=True)
    p = "/opt/beni/layout/" + topic.strip("/").replace("/", "_") + ".json"
    json.dump({"topic": topic, "raw_size": n, "schema": sch, "base": base, "fields": out}, open(p, "w"), indent=1)
    dec.kill(); pub.kill()
    print(f"== {topic} {n} B, {len(out)} fields")
    for e in out:
        print(f"  {e['off']:4d} {e['size']:3d}  {e['path']}  {e['sample']}")

for t in sys.argv[1:]:
    main(t)
