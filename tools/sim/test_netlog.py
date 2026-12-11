"""The network-log tab: its packet decoding (netdecode) and its scrolling view.
  .venv-sim/bin/python -m unittest tools/sim/test_netlog.py -v"""
import os, struct, sys, tempfile, unittest
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import beni_view as bv
import netdecode as nd


SDK = unittest.skipIf(nd.transport is None, "the SDK's decoders are not on this machine")
# Real packets, from x5emu's run/applink.log and run/a350dev.log.


class Usb(unittest.TestCase):
    FRAME = "015043580100010001000000120000001300050000002f7270632f686d732f7265706f72742f7265710101000000"

    def test_a_bus_fragment_from_the_robot(self):
        self.assertEqual(bv._parse_usb(f"20:34:54   [md_usb] ch0 OUT 46 B: {self.FRAME}"),
                         [("20:34:54", "RX", "46", "XCHIP", "/rpc/hms/report/req  seq 18  5 B: 0101000000")])

    def test_to_the_robot_is_tx(self):
        self.assertEqual(bv._parse_usb(f"20:34:54.250   [md_usb] ch1 IN 46 B: {self.FRAME}")[0][:3], ("20:34:54.250", "TX", "46"))

    def test_a_frame_the_log_cut_short_says_so(self):
        text = nd.xchip(bytes.fromhex(self.FRAME)[:30])[0][1]
        self.assertIn("log has its first 30 B", text)
        self.assertTrue(text.startswith("/rpc/hms…"), text)

    def test_more_fragments_flag(self):
        b = bytearray(bytes.fromhex(self.FRAME)); b[6] = 2
        self.assertIn("more fragments follow", nd.xchip(bytes(b))[0][1])

    def test_not_a_bus_fragment_stays_bytes(self):
        self.assertEqual(nd.xchip(b"\x00\x01\x02"), [("USB", "000102")])

    def test_the_relay_note(self):
        self.assertEqual(bv._parse_usb("19:40:02 udp relay: host program at port 51000"),
                         [("19:40:02", "--", "", "RELAY", "host program at port 51000")])

    def test_other_lines_are_not_packets(self):
        for ln in ("", "19:40:41 a350: started", "20:35:03   [adbd] CNXN from host", "19:40:41 [md_usb] ch0 OUT 3 B: zz"):
            self.assertEqual(bv._parse_usb(ln), [], ln)


class AppLink(unittest.TestCase):
    def test_handshake_and_leave(self):
        link = nd.AppLink()
        self.assertEqual(bv._parse_applink("20:33:55.672 TX 8 7563703a73796e63", link), [("20:33:55.672", "TX", "8", "UCP", "handshake: sync")])
        self.assertEqual(link.decode("RX", b"ucp:ack"), [("UCP", "handshake: ack")])
        self.assertEqual(link.decode("TX", b"ucp:leav"), [("UCP", "session closed (leave)")])

    @SDK
    def test_session_open_and_a_declaration(self):
        link = nd.AppLink()
        self.assertEqual(link.decode("TX", bytes.fromhex("510d0100020015006f1a6d1fa700420400420a0000")),
                         [("ZENOH", "OpenSyn lease=10000ms sn=0 cookie=0B")])
        self.assertEqual(link.decode("RX", bytes.fromhex("510d030002001b00c4c8fb8ba700420a0025001e20010003617070")),
                         [("ZENOH", "declare #1 = app")])

    @SDK
    def test_a_command_reads_as_its_fields(self):
        """The whole of a real session: the parameter query for Ego (group 1, parameter 5) reads as that."""
        link, rows = nd.AppLink(), []
        with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "testdata", "applink_session.log")) as f:
            for ln in f:
                rows += bv._parse_applink(ln, link)
        cmds = [r[4] for r in rows if r[3] == "CMD"]
        self.assertEqual(cmds, ["app/cmd/parameter/query_req  seqNum=1 data={modeType=1 paramId=5}",
                                "app/cmd/common/ping_req  seqNum=2 data={}"])
        self.assertIn(("ZENOH", "keep-alive"), [r[3:] for r in rows])
        self.assertEqual(rows[-1][3:], ("UCP", "session closed (leave)"))

    def test_other_lines_are_not_packets(self):
        for ln in ("", "TX 8 00", "20:01:02 UP 3 aabbcc", "20:01:02 TX 3 zz", "20:01:02 TX 3 abc"):
            self.assertEqual(bv._parse_applink(ln, nd.AppLink()), [], ln)


AP, STA = bytes.fromhex("9c1234567801"), bytes.fromhex("020000be7101")


def eth(dst, src, kind, body):
    return dst + src + struct.pack(">H", kind) + body


def udp(src, sp, dst, dp, data):
    seg = struct.pack(">HHHH", sp, dp, 8 + len(data), 0) + data
    ip = struct.pack(">BBHHHBBH4s4s", 0x45, 0, 20 + len(seg), 0, 0, 64, 17, 0, bytes(src), bytes(dst))
    return ip + seg


def dhcp(kind, yours=(0, 0, 0, 0), asks=None):
    b = bytes([1, 1, 6, 0]) + bytes(12) + bytes(yours) + bytes(8) + STA + bytes(10) + bytes(192) + b"\x63\x82\x53\x63"
    b += bytes([53, 1, kind]) + (bytes([50, 4]) + bytes(asks) if asks else b"") + b"\xff"
    return b


def mgmt(sub, body):
    return bytes([sub << 4, 0]) + bytes(2) + AP + STA + AP + bytes(2) + body


class Wifi(unittest.TestCase):
    """Frames built here to the standards' layouts (no Wi-Fi capture exists yet)."""

    def test_arp(self):
        ask = struct.pack(">HHBBH", 1, 0x0800, 6, 4, 1) + STA + bytes([192, 168, 7, 2]) + bytes(6) + bytes([192, 168, 7, 1])
        self.assertEqual(nd.ethernet(eth(b"\xff" * 6, STA, 0x0806, ask)), [("ARP", "who has 192.168.7.1? tell 192.168.7.2")])
        say = struct.pack(">HHBBH", 1, 0x0800, 6, 4, 2) + AP + bytes([192, 168, 7, 1]) + STA + bytes([192, 168, 7, 2])
        self.assertEqual(nd.ethernet(eth(STA, AP, 0x0806, say)), [("ARP", "192.168.7.1 is at 9c:12:34:56:78:01")])

    def test_dhcp(self):
        f = eth(b"\xff" * 6, STA, 0x0800, udp((0, 0, 0, 0), 68, (255, 255, 255, 255), 67, dhcp(3, asks=(192, 168, 7, 2))))
        self.assertEqual(nd.ethernet(f), [("DHCP", "request  asks for 192.168.7.2  client 02:00:00:be:71:01")])
        f = eth(STA, AP, 0x0800, udp((192, 168, 7, 1), 67, (192, 168, 7, 2), 68, dhcp(5, yours=(192, 168, 7, 2))))
        self.assertEqual(nd.ethernet(f), [("DHCP", "ack  your address 192.168.7.2  client 02:00:00:be:71:01")])

    def test_the_app_link_inside_wifi_is_decoded_as_the_app_link(self):
        f = eth(AP, STA, 0x0800, udp((192, 168, 7, 2), 50000, (192, 168, 7, 1), 9007, b"ucp:sync"))
        self.assertEqual(nd.ethernet(f, nd.AppLink(), "TX"), [("UCP", "handshake: sync")])

    def test_other_udp_shows_its_ends(self):
        f = eth(AP, STA, 0x0800, udp((192, 168, 7, 2), 50000, (192, 168, 7, 1), 1234, b"hello"))
        self.assertEqual(nd.ethernet(f, nd.AppLink()), [("UDP", "192.168.7.2:50000 -> 192.168.7.1:1234  5 B: hello")])

    def test_the_key_handshake_messages_are_numbered(self):
        def key(info):
            return bytes([2, 3, 0, 95, 2]) + struct.pack(">H", info) + bytes(92)
        for n, info in ((1, 0x008A), (2, 0x010A), (3, 0x13CA), (4, 0x030A)):
            self.assertEqual(nd.ethernet(eth(STA, AP, 0x888E, key(info)))[0],
                             ("EAPOL", f"key handshake message {n} of 4  9c:12:34:56:78:01 -> 02:00:00:be:71:01"))

    def test_management_frames(self):
        self.assertEqual(nd.mgmt(mgmt(11, struct.pack("<HHH", 0, 2, 0))),
                         [("802.11", "authentication  02:00:00:be:71:01 -> 9c:12:34:56:78:01  algorithm 0 step 2 status 0")])
        self.assertEqual(nd.mgmt(mgmt(1, struct.pack("<HHH", 0x0411, 0, 0xC001)))[0][1].split("  ")[-1], "status 0 id 1")
        self.assertEqual(nd.mgmt(mgmt(12, struct.pack("<H", 3)))[0][1].split("  ")[-1], "reason 3")
        self.assertIn("network 'Beni-900001'", nd.mgmt(mgmt(0, struct.pack("<HH", 0x0411, 10) + bytes([0, 11]) + b"Beni-900001"))[0][1])

    def test_short_or_unknown_frames_stay_bytes(self):
        self.assertEqual(nd.ethernet(b"\x01\x02"), [("ETH", "0102")])
        self.assertEqual(nd.mgmt(b"\xb0\x00"), [("802.11", "b000")])
        self.assertEqual(nd.ethernet(eth(AP, STA, 0x1234, b"abc"))[0][0], "ETH")

    def test_a_log_line(self):
        f = eth(AP, STA, 0x0800, udp((192, 168, 7, 2), 50000, (192, 168, 7, 1), 9007, b"ucp:sync"))
        self.assertEqual(bv._parse_wlan(f"21:00:00.123 TX data {len(f)} {f.hex()}", nd.AppLink()),
                         [("21:00:00.123", "TX", str(len(f)), "UCP", "handshake: sync")])
        self.assertEqual(bv._parse_wlan("21:00:00.123 RX mgmt 2 b000", nd.AppLink())[0][3], "802.11")
        for ln in ("", "21:00:00 TX 3 aabbcc", "21:00:00 TX ctrl 1 00", "21:00:00 RX data 1 zz"):
            self.assertEqual(bv._parse_wlan(ln, nd.AppLink()), [], ln)

    def test_the_models_own_log_lines(self):
        """x5_lz110.c aic_wlan_log: no time, direction as an arrow, the first 48 bytes."""
        auth = mgmt(11, struct.pack("<HHH", 0, 2, 0))
        (row,) = bv._parse_wlan(f"> kind=1 len={len(auth)} {auth.hex()}", nd.AppLink())
        self.assertEqual(row[1:4], ("RX", str(len(auth)), "802.11"))
        self.assertRegex(row[0], r"^\d\d:\d\d:\d\d$")
        self.assertTrue(row[4].endswith("algorithm 0 step 2 status 0"), row[4])
        f = eth(AP, STA, 0x0800, udp((192, 168, 7, 2), 50000, (192, 168, 7, 1), 1234, bytes(200)))
        (row,) = bv._parse_wlan(f"< kind=0 len={len(f)} {f[:48].hex()}", nd.AppLink())
        self.assertEqual(row[1:4], ("TX", str(len(f)), "UDP"))
        self.assertTrue(row[4].endswith("(log has its first 48 B)"), row[4])
        self.assertEqual(bv._parse_wlan("> kind=2 len=1 00", nd.AppLink()), [])

    def test_the_wifi_tab_waits_for_its_file_then_follows_it(self):
        with tempfile.TemporaryDirectory() as d:
            net, pos = bv.NetLog(run_dir=d, wifi=True), {}
            with open(os.path.join(d, "applink.log"), "w") as f:          # the other tab's file is not this tab's
                f.write("20:33:55.672 TX 8 7563703a73796e63\n")
            net.poll(pos)
            self.assertEqual(net.view(16), ([], "waiting for x5emu's run/wlan.log (the Wi-Fi station's tap)"))
            with open(os.path.join(d, "wlan.log"), "w") as f:
                f.write("21:00:00.123 RX mgmt 2 b000\n")
            net.poll(pos)
            self.assertEqual(net.view(16)[1], "wifi station   1 packets   live")


class View(unittest.TestCase):
    def log(self, n):
        net = bv.NetLog(run_dir="/nonexistent")
        net.rows.extend((str(i), "RX", "1", "", "") for i in range(n))
        return net

    def test_it_follows_the_newest(self):
        net = self.log(40)
        self.assertEqual([r[0] for r in net.view(16)[0]], [str(i) for i in range(24, 40)])
        self.assertIn("live", net.view(16)[1])

    def test_scrolling_back_and_to_the_ends(self):
        net = self.log(40)
        net.scroll(10)
        self.assertEqual(net.view(16)[0][-1][0], "29")
        net.scroll(1000)                       # no further than the oldest
        self.assertEqual([r[0] for r in net.view(16)[0]], [str(i) for i in range(16)])
        net.scroll(-1000)                      # and back to following
        self.assertEqual(net.view(16)[0][-1][0], "39")
        self.assertEqual(net.back, 0)

    def test_fewer_packets_than_rows(self):
        net = self.log(3)
        net.scroll(5)
        self.assertEqual(len(net.view(16)[0]), 3)


class Tail(unittest.TestCase):
    """The reader that follows the emulator's log files."""

    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.net, self.pos = bv.NetLog(run_dir=self.dir.name), {}

    def tearDown(self):
        self.dir.cleanup()

    def write(self, name, text, mode="a"):
        with open(os.path.join(self.dir.name, name), mode) as f:
            f.write(text)

    def test_no_files_no_rows(self):
        self.net.poll(self.pos)
        self.assertEqual(len(self.net.rows), 0)

    def test_usb_log_is_followed_line_by_line(self):
        frame = Usb.FRAME
        self.write("a350dev.log", f"20:34:54   [md_usb] ch0 OUT 46 B: {frame}\n20:34:55   [md_usb] ch0 OUT 46 B: {frame[:40]}")
        self.net.poll(self.pos)
        self.assertEqual(len(self.net.rows), 1)                    # the unfinished second line waits
        self.write("a350dev.log", f"{frame[40:]}\n")
        self.net.poll(self.pos)
        self.assertEqual([r[0] for r in self.net.rows], ["20:34:54", "20:34:55"])
        self.net.poll(self.pos)
        self.assertEqual(len(self.net.rows), 2)                    # nothing new, nothing added

    def test_both_logs_are_read_and_a_restarted_file_is_read_again(self):
        self.write("a350dev.log", f"20:34:54   [md_usb] ch0 OUT 46 B: {Usb.FRAME}\n")
        self.write("applink.log", "20:33:55.672 TX 8 7563703a73796e63\n")
        self.net.poll(self.pos)
        self.assertEqual(sorted(r[3] for r in self.net.rows), ["UCP", "XCHIP"])
        self.assertEqual(self.net.view(16)[1].split("   ")[0], "app link + usb bus")
        self.write("applink.log", "20:40:00.000 RX 7 7563703a61636b\n", "w")     # started again: a shorter file
        self.net.poll(self.pos)
        self.assertEqual(self.net.rows[-1][3:], ("UCP", "handshake: ack"))
        self.write("a350dev.log", f"20:41:00   [md_usb] ch0 OUT 46 B: {Usb.FRAME}\n")   # the other file still followed
        self.net.poll(self.pos)
        self.assertEqual(self.net.rows[-1][0], "20:41:00")

    def test_the_whole_frame_usb_tap_replaces_the_cut_frames(self):
        self.write("a350dev.log", f"20:34:54   [md_usb] ch0 OUT 46 B: {Usb.FRAME}\n20:34:55 udp relay: host program at port 5\n")
        self.write("mdusb.log", f"20:34:54.100 RX ch0 46 {Usb.FRAME}\n20:34:54.200 TX ch1 46 {Usb.FRAME}\nnot a packet\n")
        self.net.poll(self.pos)
        self.assertEqual([(r[0], r[1], r[3]) for r in self.net.rows],
                         [("20:34:54.100", "RX", "XCHIP"), ("20:34:54.200", "TX", "XCHIP"), ("20:34:55", "--", "RELAY")])


if __name__ == "__main__":
    unittest.main()
