"""Turns the bus panel's raw packets into what they say, a line per message, the way a packet analyser does.

Three kinds of packet reach the viewer's bus panel (monitor and wifi tabs):

  app link   UDP datagrams between the phone-app side and the X5 (port 9007, on the A350 link or over wifi). Layers: UCP (reliable
             transport: handshake strings, then segments with ack and sequence numbers) -> zenoh link frames ->
             zenoh session and network messages (declarations, PUTs on app/... and device/... topics) -> the
             command's protobuf fields. Decoded with the SDK's own clean-room decoders (BeniBust-main/sdk/freewheel:
             transport, zenoh, zenoh_session, zenoh_pico, cmd_proto), the same ones its capture tool uses.
  xchip      the X5's bus fragments to the camera board over USB (md_usb, from the camera-board model's monitor socket). The 22-byte fragment
             header is laid out in x5emu/xchip.md; the topic follows it, then the payload.

  wifi       frames between the X5's own access point (wlan1) and the host-side station, as x5emu's station script
             logs them (run/wlan.log): 802.3 data frames (ARP, EAPOL key handshake, IPv4: DHCP, DNS, UDP, TCP, ICMP;
             UDP port 9007 is the app link and goes through its decoder) and 802.11 management frames
             (authentication, association and their ends). Field layouts are the public standards'.

Each packet gives one or more rows of (protocol, text). Nothing here guesses: what a layer cannot decode is shown
as that layer's bytes in hex. $BENI_SDK points at the SDK's directory; without it app-link packets stay hex."""
import os
import struct
import sys

SDK = os.environ.get("BENI_SDK") or os.path.expanduser("~/Developer/beni-re/BeniBust-main/sdk")
try:
    sys.path.insert(0, SDK)
    from freewheel import transport, zenoh, zenoh_session, zenoh_pico, cmd_proto
    from freewheel.capture import _is_session_msg, _describe_transport
except Exception as e:           # no SDK here: the app link's rows stay as hex
    transport, SDK_ERROR = None, f"{type(e).__name__}: {e}"
finally:
    if SDK in sys.path:
        sys.path.remove(SDK)

XCHIP = struct.Struct("<IHHIIHI")       # magic, kind, flags, link, sequence, topic length, payload length (xchip.md)
XCHIP_MAGIC = 0x58435001


def text_or_hex(b, limit=48):
    """Bytes as text when they are text, else hex."""
    if b and all(32 <= c < 127 for c in b):
        return b.decode("ascii")
    h = b.hex()
    return h if len(h) <= limit else h[:limit] + "…"


def fields(d):
    """A decoded command's fields as name=value, bytes in hex, floats short."""
    def show(v):
        if isinstance(v, (bytes, bytearray)):
            return v.hex() or '""'
        if isinstance(v, float):
            return f"{v:g}"
        if isinstance(v, dict):
            return "{" + fields(v) + "}"
        return str(v)
    return " ".join(f"{k}={show(v)}" for k, v in d.items())


def xchip(frame):
    """One USB bus fragment -> [(protocol, text)]."""
    if len(frame) < XCHIP.size or struct.unpack_from("<I", frame)[0] != XCHIP_MAGIC:
        return [("USB", text_or_hex(frame))]
    _, kind, flags, link, seq, tlen, plen = XCHIP.unpack_from(frame)
    topic = frame[XCHIP.size:XCHIP.size + tlen].decode("utf-8", "replace")
    payload = frame[XCHIP.size + tlen:XCHIP.size + tlen + plen]
    if len(frame) < XCHIP.size + tlen + plen:        # the emulator's log keeps only the start of a long frame
        cut = f"  (log has its first {len(frame)} B)"
        return [("XCHIP", f"{topic}{'…' if len(frame) < XCHIP.size + tlen else ''}  seq {seq}  {plen} B{cut}")]
    more = "  more fragments follow" if flags & 2 else ""
    kind = "" if kind == 1 else f"  kind {kind}"
    return [("XCHIP", f"{topic}  seq {seq}{kind}{more}  {plen} B" + (f": {text_or_hex(payload)}" if payload else ""))]


class AppLink:
    """The app link's decoder. It keeps what the two ends declared (zenoh resource ids -> topics), one table per
    direction, so later messages that name a topic by number read as the topic."""

    def __init__(self):
        self.pico = {} if transport is None else {"TX": zenoh_pico.ZenohPicoDecoder(), "RX": zenoh_pico.ZenohPicoDecoder()}

    def decode(self, direction, datagram):
        """One UDP datagram -> [(protocol, text)]."""
        if datagram[:4] == b"ucp:":
            what = {b"ucp:sync": "handshake: sync", b"ucp:ack": "handshake: ack", b"ucp:leav": "session closed (leave)"}
            return [("UCP", what.get(datagram.split(b"\0", 1)[0], text_or_hex(datagram)))]
        if transport is None:
            return [("UDP", datagram.hex())]
        segs = transport.decode_segments(datagram)
        if not segs:
            return [("UDP", datagram.hex())]
        rows = []
        for s in segs:
            head = f"sn {s['sn']} ack {s['una']}"
            payload = s["payload"]
            if s["sack"]:
                head += f" sack next {s['sack'][0]}"
            if not payload or s["channel"] not in transport.ZENOH_CHANNELS or payload[0] not in zenoh.ALL_TAGS:
                rows.append(("UCP", f"ch{s['channel']} {head}" + (f"  {len(payload)} B: {text_or_hex(payload)}" if payload else "")))
                continue
            for fr in zenoh.iter_frames(payload):
                if not fr.is_data:
                    rows.append(("ZLINK", f"{fr.type.name.lower()} epoch {fr.epoch}   ({head})"))
                elif _is_session_msg(fr.payload):
                    rows.append(("ZENOH", _describe_transport(zenoh_session.decode_transport(fr.payload))))
                else:
                    msgs = self.pico[direction].decode_batch(fr.payload)
                    name = zenoh_pico._T_NAMES.get(fr.payload[0] & 0x1F) if fr.payload else None     # e.g. KEEP_ALIVE
                    rows += [self.message(m) for m in msgs] or [
                        ("ZENOH", name.lower().replace("_", "-") if name and len(fr.payload) == 1
                         else f"{len(fr.payload)} B: {text_or_hex(fr.payload)}")]
        return rows

    def message(self, m):
        if isinstance(m, zenoh_pico.Put):
            try:
                cmd = cmd_proto.decode_cmd(m.keyexpr, m.payload)
                cmd.pop("raw", None)           # the same fields again, undigested
                return ("CMD", f"{m.keyexpr}  {fields(cmd)}")
            except Exception:        # not a command the schemas know: its value as the zenoh layer reads it
                return ("ZENOH", f"put {m.keyexpr} = {m.value()}")
        if isinstance(m, zenoh_pico.Del):
            return ("ZENOH", f"delete {m.keyexpr}")
        if isinstance(m, zenoh_pico.DeclareKeyExpr):
            return ("ZENOH", f"declare #{m.rid} = {m.keyexpr}")
        return ("ZENOH", f"{m.kind.lower()}")


# ---- wifi: 802.3 data frames and 802.11 management frames ----
APP_PORT = 9007
MGMT = {0: "association request", 1: "association response", 2: "reassociation request", 3: "reassociation response",
        4: "probe request", 5: "probe response", 8: "beacon", 10: "disassociation", 11: "authentication",
        12: "deauthentication", 13: "action"}
DHCP = {1: "discover", 2: "offer", 3: "request", 4: "decline", 5: "ack", 6: "nak", 7: "release", 8: "inform"}


def mac(b):
    return "broadcast" if b == b"\xff" * 6 else b.hex(":")


def ip4(b):
    return ".".join(str(c) for c in b)


def mgmt(frame):
    """One 802.11 management frame -> [(protocol, text)]."""
    if len(frame) < 24:
        return [("802.11", text_or_hex(frame))]
    fc = frame[0]
    if (fc >> 2) & 3 != 0:
        return [("802.11", f"not a management frame (frame control {frame[:2].hex()})  {len(frame)} B")]
    sub, body = fc >> 4, frame[24:]
    text = f"{MGMT.get(sub, f'management subtype {sub}')}  {mac(frame[10:16])} -> {mac(frame[4:10])}"
    u16 = lambda o: struct.unpack_from("<H", body, o)[0]
    if sub == 11 and len(body) >= 6:
        text += f"  algorithm {u16(0)} step {u16(2)} status {u16(4)}"
    elif sub in (1, 3) and len(body) >= 6:
        text += f"  status {u16(2)} id {u16(4) & 0x3FFF}"
    elif sub in (10, 12) and len(body) >= 2:
        text += f"  reason {u16(0)}"
    elif sub in (0, 2) and len(body) >= 6 and body[4] == 0 and 6 + body[5] <= len(body):       # first element: the network's name
        text += f"  network {body[6:6 + body[5]].decode('utf-8', 'replace')!r}"
    return [("802.11", text)]


def eapol(body):
    if len(body) < 4:
        return text_or_hex(body)
    kind = body[1]
    if kind != 3 or len(body) < 99:
        return {0: "EAP packet", 1: "start", 2: "logoff"}.get(kind, f"type {kind}") + f"  {len(body)} B"
    info, = struct.unpack_from(">H", body, 5)
    ack, mic, install, secure, pairwise = info & 0x80, info & 0x100, info & 0x40, info & 0x200, info & 0x08
    if not pairwise:
        return "group key " + ("message 1 of 2" if ack else "message 2 of 2")
    n = 1 if ack and not mic else 3 if ack and mic and install else 4 if mic and secure else 2
    return f"key handshake message {n} of 4"


def dhcp(udp):
    """A BOOTP/DHCP message's type, and the address it concerns."""
    if len(udp) < 240 or udp[236:240] != b"\x63\x82\x53\x63":
        return f"{len(udp)} B"
    kind, o, asked = None, 240, None
    while o + 2 <= len(udp) and udp[o] != 255:
        if udp[o] == 0:
            o += 1
            continue
        t, n = udp[o], udp[o + 1]
        v = udp[o + 2:o + 2 + n]
        if t == 53 and n == 1:
            kind = v[0]
        if t == 50 and n == 4:
            asked = ip4(v)
        o += 2 + n
    yours = ip4(udp[16:20])
    text = DHCP.get(kind, f"type {kind}")
    if yours != "0.0.0.0":
        text += f"  your address {yours}"
    elif asked:
        text += f"  asks for {asked}"
    return text + f"  client {mac(udp[28:34])}"


def dns(udp):
    if len(udp) < 12:
        return f"{len(udp)} B"
    flags, questions, answers = struct.unpack_from(">HHH", udp, 2)
    name, o = [], 12
    while questions and o < len(udp) and udp[o] and udp[o] < 64:
        name.append(udp[o + 1:o + 1 + udp[o]].decode("ascii", "replace"))
        o += 1 + udp[o]
    return ("answer" if flags & 0x8000 else "query") + (f" {'.'.join(name)}" if name else "") + (f"  {answers} answers" if flags & 0x8000 else "")


def ethernet(frame, link=None, direction="TX"):
    """One 802.3 frame -> [(protocol, text)]. link: an AppLink, given the app link's datagrams (UDP port 9007)."""
    if len(frame) < 14:
        return [("ETH", text_or_hex(frame))]
    kind, = struct.unpack_from(">H", frame, 12)
    body = frame[14:]
    if kind == 0x0806 and len(body) >= 28:
        op, = struct.unpack_from(">H", body, 6)
        if op == 1:
            return [("ARP", f"who has {ip4(body[24:28])}? tell {ip4(body[14:18])}")]
        return [("ARP", f"{ip4(body[14:18])} is at {mac(body[8:14])}")]
    if kind == 0x888E:
        return [("EAPOL", f"{eapol(body)}  {mac(frame[6:12])} -> {mac(frame[0:6])}")]
    if kind == 0x0800 and len(body) >= 20 and body[0] >> 4 == 4:
        ihl, proto = (body[0] & 15) * 4, body[9]
        src, dst = ip4(body[12:16]), ip4(body[16:20])
        total, = struct.unpack_from(">H", body, 2)
        seg = body[ihl:max(ihl, min(total, len(body)))]
        if proto == 17 and len(seg) >= 8:
            sp, dp = struct.unpack_from(">HH", seg)
            data = seg[8:]
            if APP_PORT in (sp, dp) and link is not None:
                return link.decode(direction, data)
            if {sp, dp} & {67, 68}:
                return [("DHCP", dhcp(data))]
            if 53 in (sp, dp):
                return [("DNS", dns(data))]
            return [("UDP", f"{src}:{sp} -> {dst}:{dp}  {len(data)} B" + (f": {text_or_hex(data, 32)}" if data else ""))]
        if proto == 6 and len(seg) >= 20:
            sp, dp = struct.unpack_from(">HH", seg)
            flags = "".join(n for bit, n in ((2, "SYN "), (16, "ACK "), (1, "FIN "), (4, "RST "), (8, "PSH ")) if seg[13] & bit).strip()
            return [("TCP", f"{src}:{sp} -> {dst}:{dp}  [{flags}]  {len(seg) - (seg[12] >> 4) * 4} B")]
        if proto == 1 and len(seg) >= 8:
            what = {8: "echo request", 0: "echo reply", 3: "destination unreachable"}.get(seg[0], f"type {seg[0]}")
            return [("ICMP", f"{what}  {src} -> {dst}")]
        return [("IPv4", f"protocol {proto}  {src} -> {dst}  {len(seg)} B")]
    if kind == 0x86DD and len(body) >= 40:
        return [("IPv6", f"next header {body[6]}  {len(body) - 40} B  {mac(frame[6:12])} -> {mac(frame[0:6])}")]
    return [("ETH", f"type {kind:#06x}  {mac(frame[6:12])} -> {mac(frame[0:6])}  {len(body)} B")]
