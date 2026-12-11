"""Turns the network log's raw packets into what they say, a line per message, the way a packet analyser does.

Two kinds of packet reach the viewer's network-log tab:

  app link   UDP datagrams between the phone-app side and the X5 (x5emu's run/applink.log). Layers: UCP (reliable
             transport: handshake strings, then segments with ack and sequence numbers) -> zenoh link frames ->
             zenoh session and network messages (declarations, PUTs on app/... and device/... topics) -> the
             command's protobuf fields. Decoded with the SDK's own clean-room decoders (BeniBust-main/sdk/freewheel:
             transport, zenoh, zenoh_session, zenoh_pico, cmd_proto), the same ones its capture tool uses.
  xchip      the X5's bus fragments to the camera board over USB (x5emu's run/a350dev.log). The 22-byte fragment
             header is laid out in x5emu/xchip.md; the topic follows it, then the payload.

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
