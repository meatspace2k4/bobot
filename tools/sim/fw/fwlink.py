#!/usr/bin/env python3
"""The VM end of the sim's link to Beni's firmware. Runs as root in the Linux VM that holds the robot's root
filesystem (/opt/beni/root, firmware at /md inside it). Starts the firmware's own programs and joins their bus to
whoever started this, over stdin/stdout, one JSON object a line:

  in   {"pub": "/status/control/status", "f": {"data.velocity_x": 0.1, ...}}   publish a message on the bus
  out  {"topic": "/cmd/control/ctrl_cmd", "f": {"data.velocity_x": 0.0, ...}}  a message the firmware published
  out  {"log": "..."}                                                          a line the firmware logged

Messages go on and come off the bus through the firmware's own tool, md_busmon; the byte layouts are the ones
layout.py found with it (/opt/beni/layout)."""
import json, os, pty, struct, subprocess, sys, threading, time

RUN = ["/opt/beni/run.sh"]
BUSMON = RUN + ["/md/bin/md_busmon"]
LAYOUT = "/opt/beni/layout/"
FRAME = "/opt/beni/root/dev/shm/head_cam.nv12"     # the head camera's latest picture
FRAME_AT = 0x10000000                               # the address the frame messages give for it
PROGRAMS = sys.argv[1].split(",") if len(sys.argv) > 1 else ["md_sys", "md_function_v2"]
WATCH = ["/cmd/control/ctrl_cmd", "/status/scheduler/status", "/cmd/led/ctrl_oneway", "/cmd/led/effect_ctrl",
         "/cmd/audio/play_file_req", "/cmd/tracking/target_stream_ctrl", "/cmd/parameter/update_rsp",
         "/cmd/tracking/ctrl_cmd"]
out_lock = threading.Lock()


def emit(o):
    with out_lock:
        sys.stdout.write(json.dumps(o, ensure_ascii=False) + "\n")
        sys.stdout.flush()


LISTS = {"/data/tracking/target_data": (48, 24, 5, {"id": ("<B", 0), "center_pos_x": ("<f", 4), "center_pos_y": ("<f", 8),
                                                  "width": ("<f", 12), "height": ("<f", 16), "target_state": ("<B", 20)})}
LIST_PATH = {"/data/tracking/target_data": "data.targets"}


class Packer:
    """A topic's raw frame from field values, by the layout layout.py wrote."""

    def __init__(self, topic):
        L = json.load(open(LAYOUT + topic.strip("/").replace("/", "_") + ".json"))
        self.n = L["raw_size"]
        kinds = {f["path"]: f["field_type"] for f in L["schema"]["fields"]}
        self.at = {}
        for f in L["fields"]:
            path = f["path"]
            if path.endswith(".prefix_hex"):
                self.at[path[:-len(".prefix_hex")]] = ("bytes", f["off"], f["size"])
                continue
            kind = kinds.get(path.split("[")[0], "")
            size = f["size"]
            if kind in ("float", "double"):
                fmt = "<f" if kind == "float" else "<d"
                # a float's low byte set to 1 is all the probe moved: the field starts there
                self.at[path] = (fmt, f["off"], struct.calcsize(fmt))
            else:
                signed = kind.startswith(("sint", "int"))
                width = 8 if "64" in kind else size if size in (1, 2, 4) else 4
                self.at[path] = ("<" + {1: "b", 2: "h", 4: "i", 8: "q"}[width] if signed else
                                 "<" + {1: "B", 2: "H", 4: "I", 8: "Q"}[width], f["off"], width)
        self.seq = 0
        if topic == "/data/target/person_keypoints":     # fifty-one floats from the first one's place
            first = self.at["data.keypoints[0]"][1]
            for k in range(51):
                self.at[f"data.keypoints[{k}]"] = ("<f", first + 4 * k, 4)

        # lists of structs, which the one-byte probe does not map: (first offset, struct size, count, members),
        # checked against md_busmon's decode of a published frame
        first, step, count, members = LISTS.get(topic, (0, 0, 0, {}))
        for k in range(count):
            for name, (fmt, off) in members.items():
                self.at[f"{LIST_PATH[topic]}[{k}].{name}"] = (fmt, first + step * k + off, struct.calcsize(fmt))

    def frame(self, fields):
        b = bytearray(self.n)
        self.seq += 1
        b[0] = 1
        struct.pack_into("<Q", b, 16, time.monotonic_ns())
        for path, v in fields.items():
            a = self.at.get(path)
            if a is None:
                continue
            fmt, off, size = a
            if fmt == "bytes":
                raw = bytes.fromhex(v)[:size]
                b[off:off + len(raw)] = raw
            else:
                struct.pack_into(fmt, b, off, v if "f" in fmt or "d" in fmt else int(v))
        if "header.seq_num" in self.at and "header.seq_num" not in fields:
            fmt, off, _ = self.at["header.seq_num"]
            struct.pack_into(fmt, b, off, self.seq & 0xFFFFFFFF)
        return bytes(b)


class Publisher:
    def __init__(self, topic):
        self.packer, self.topic = Packer(topic), topic
        self.p = subprocess.Popen(BUSMON + ["topic", "publish", "-t", topic, "--stdin-hex", "--on-full", "drop"],
                                  stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, text=True)

    def send(self, fields):
        try:
            self.p.stdin.write(self.packer.frame(fields).hex() + "\n")
            self.p.stdin.flush()
        except BrokenPipeError:
            emit({"down": f"md_busmon publishing {self.topic} stopped"})
            raise SystemExit(1)


def flat(o, p=""):
    out = {}
    if isinstance(o, dict):
        if set(o) >= {"bytes", "prefix_hex"}:
            return {p: o["prefix_hex"]}
        for k, v in o.items():
            out.update(flat(v, f"{p}.{k}" if p else k))
    elif isinstance(o, list):
        for i, v in enumerate(o):
            out.update(flat(v, f"{p}[{i}]"))
    else:
        out[p] = o
    return out


def watch(topic, rate=1000):
    """md_busmon decodes the topic; it writes whole lines only to a terminal, so it gets one."""
    mfd, sfd = pty.openpty()
    subprocess.Popen(BUSMON + ["--json", "--no-color", "topic", "decode", "-t", topic, "--decode-rate", str(rate)],
                     stdout=sfd, stderr=subprocess.DEVNULL, stdin=subprocess.DEVNULL)
    os.close(sfd)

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
                    try:
                        emit({"topic": topic, "f": flat(json.loads(line)["data"]["decoded"]["fields"])})
                    except (ValueError, KeyError):
                        pass
    threading.Thread(target=rd, daemon=True).start()


def logs(fd):
    """The firmware logs to the chip's log device; setup.sh makes that a pipe, so the programs' lines come in the
    order written (each program keeps its own place in a plain file and they write over each other). A program
    waits on a full pipe, so this only reads: the lines that are sent on (md_function_v2's, and the controller's
    state and fault changes) go through a queue that drops when the link is slow."""
    import queue
    q = queue.Queue(maxsize=4000)

    def send():
        while True:
            emit({"log": q.get()})
    threading.Thread(target=send, daemon=True).start()
    buf = b""
    while True:
        c = os.read(fd, 1 << 20)
        if not c:
            time.sleep(0.05)
            continue
        buf += c
        parts = buf.split(b"\x00")
        buf = parts.pop()
        for p in parts:
            if b".rs:" not in p and b"/fsm]" not in p and b"fault" not in p:
                continue
            s = p.decode("utf-8", "replace").strip()
            if "|" in s and "]" in s:
                try:
                    q.put_nowait(s.split("]", 3)[-1].strip() if s.count("]") >= 3 else s)
                except queue.Full:
                    pass


def main():
    # one link in the VM at a time: the programs, their log, the motor lines and the IMUs are the VM's, not a link's.
    # The lock goes when this process does.
    import fcntl
    lock = open("/opt/beni/fwlink.lock", "w")
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        emit({"busy": "another link is running the firmware in this VM"})
        return
    subprocess.run(["/opt/beni/setup.sh"], check=True)
    # by its file: a firmware program renames itself once it runs (md_function_v2 shows as "function-sched")
    stale = "for p in $(ps -eo pid,args | awk '$2 ~ /^\\/md\\/bin\\/md_/ {print $1}'); do kill -9 $p; done"
    subprocess.run(stale, shell=True)      # one firmware on the bus: none left from an earlier run
    time.sleep(0.5)
    # the log pipe has its reader before a program opens it to write (an open to write waits for one)
    logfd = os.open("/opt/beni/root/dev/log_main", os.O_RDWR)
    fcntl.fcntl(logfd, 1031, 1 << 20)                # F_SETPIPE_SZ: room for a burst of lines
    threading.Thread(target=logs, args=(logfd,), daemon=True).start()
    procs = []
    if "md_control" in PROGRAMS:
        # md_control drives hardware: the simulated body is that hardware, and is there before md_control starts
        # (in a process of its own: its motor and IMU timing must not wait on this one's work)
        subprocess.run(["sh", "/opt/beni/iio.sh"], check=True)
        hw = subprocess.Popen([sys.executable, "/opt/beni/body.py"], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                              stderr=open("/opt/beni/body.err", "wb"), text=True)
        hw.stdin.write(json.dumps(json.loads(sys.stdin.readline())["body"]) + "\n")
        hw.stdin.flush()
        procs.append(hw)

        def relay():
            for line in hw.stdout:
                with out_lock:
                    sys.stdout.write(line)
                    sys.stdout.flush()
        threading.Thread(target=relay, daemon=True).start()
        time.sleep(1.0)
    for p in PROGRAMS:      # in the robot's own start order; md_sys holds the parameter store the others ask
        out = open(f"/opt/beni/{p}.out", "wb")      # what the program prints, kept for reading after a run
        procs.append(subprocess.Popen(RUN + ["/md/bin/" + p], stdout=out, stderr=subprocess.STDOUT))
        time.sleep(3.0 if p == "md_sys" else 0.2)
    for t in WATCH:
        watch(t)
    if "md_control" in PROGRAMS:
        watch("/status/control/status", 10)      # the controller's own account of the body, ten a second
    pubs, frames = {}, 0
    emit({"ready": PROGRAMS})
    try:
        for line in sys.stdin:
            try:
                m = json.loads(line)
            except ValueError:
                continue
            fr = m.get("frame")
            if fr:
                # the head camera's picture: NV12 in the robot root's shared memory, and the firmware's two frame
                # messages pointing at it (luma plane, then chroma plane)
                import base64
                raw, w, h = base64.b64decode(fr["nv12"]), fr["w"], fr["h"]
                with open(FRAME + ".new", "wb") as f:
                    f.write(raw)
                os.replace(FRAME + ".new", FRAME)
                frames += 1
                now = time.monotonic_ns()
                y, uv = w * h, w * h // 2
                for t, f in (("/data/main/image_stream", {"data.data.size[0]": y, "data.data.size[1]": uv,
                                                          "data.data.phys_addr[0]": FRAME_AT, "data.data.phys_addr[1]": FRAME_AT + y,
                                                          "data.data.width": w, "data.data.height": h, "data.attr.seq": frames,
                                                          "data.attr.pts": now // 1000, "data.msg_ts_ns": now}),
                             ("/data/camera/framedata", {"data.version": 1, "data.seq": frames, "data.pts": now // 1000,
                                                         "data.plant_num": 2, "data.size[0]": y, "data.size[1]": uv,
                                                         "data.phys_addr[0]": FRAME_AT, "data.phys_addr[1]": FRAME_AT + y,
                                                         "data.msg_ts_ns": now, "data.width": w, "data.height": h})):
                    if t not in pubs:
                        pubs[t] = Publisher(t)
                    pubs[t].send(f)
                continue
            t = m.get("pub")
            if t:
                if t not in pubs:
                    pubs[t] = Publisher(t)
                pubs[t].send(m.get("f", {}))
    finally:
        for p in procs:
            p.terminate()
        subprocess.run(stale, shell=True)


main()
