"""The network-log tab: its packet decoding (netdecode) and its scrolling view.
  .venv-sim/bin/python -m unittest tools/sim/test_netlog.py -v"""
import base64, collections, json, os, shutil, socket, struct, sys, tempfile, threading, time, unittest
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import beni_view as bv
import netdecode as nd


SDK = unittest.skipIf(nd.transport is None, "the SDK's decoders are not on this machine")
# Real packets, from x5emu's run/applink.log and run/a350dev.log.


class Usb(unittest.TestCase):
    FRAME = "015043580100010001000000120000001300050000002f7270632f686d732f7265706f72742f7265710101000000"

    def test_a_bus_fragment(self):
        self.assertEqual(nd.xchip(bytes.fromhex(self.FRAME)), [("XCHIP", "/rpc/hms/report/req  seq 18  5 B: 0101000000")])

    def test_a_cut_frame_says_so(self):
        text = nd.xchip(bytes.fromhex(self.FRAME)[:30])[0][1]
        self.assertIn("log has its first 30 B", text)
        self.assertTrue(text.startswith("/rpc/hms…"), text)

    def test_more_fragments_flag(self):
        b = bytearray(bytes.fromhex(self.FRAME)); b[6] = 2
        self.assertIn("more fragments follow", nd.xchip(bytes(b))[0][1])

    def test_not_a_bus_fragment_stays_bytes(self):
        self.assertEqual(nd.xchip(b"\x00\x01\x02"), [("USB", "000102")])


class AppLink(unittest.TestCase):
    def test_handshake_and_leave(self):
        link = nd.AppLink()
        self.assertEqual(link.decode("TX", b"ucp:sync"), [("UCP", "handshake: sync")])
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
        """The whole of a real session (captured on the relay): the parameter query for Ego (group 1, parameter 5)
        reads as that."""
        link, rows = nd.AppLink(), []
        with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "testdata", "applink_session.log")) as f:
            for ln in f:
                t, d, n, hx = ln.split()
                rows += link.decode(d, bytes.fromhex(hx))
        self.assertEqual([text for proto, text in rows if proto == "CMD"],
                         ["app/cmd/parameter/query_req  seqNum=1 data={modeType=1 paramId=5}",
                          "app/cmd/common/ping_req  seqNum=2 data={}"])
        self.assertIn(("ZENOH", "keep-alive"), rows)
        self.assertEqual(rows[-1], ("UCP", "session closed (leave)"))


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

    def test_the_models_log_format(self):
        """x5emu fbfcb73: TIME DIR KIND LENGTH HEX, arrows and 0/1, the whole frame."""
        self.assertEqual(bv._parse_wlan("21:06:26.123 < 1 30 " + mgmt(11, struct.pack("<HHH", 0, 1, 0)).hex(), nd.AppLink()),
                         [("21:06:26.123", "TX", "30", "802.11", "authentication  02:00:00:be:71:01 -> 9c:12:34:56:78:01  algorithm 0 step 1 status 0")])
        f = eth(STA, AP, 0x0800, udp((192, 168, 7, 1), 9007, (192, 168, 7, 2), 50000, b"ucp:ack"))
        self.assertEqual(bv._parse_wlan(f"21:06:27.000 > 0 {len(f)} {f.hex()}", nd.AppLink()),
                         [("21:06:27.000", "RX", str(len(f)), "UCP", "handshake: ack")])
        self.assertEqual(bv._parse_wlan("21:06:27.000 > 2 1 00", nd.AppLink()), [])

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
            net = bv.WifiLog(run=d)
            net.poll()
            self.assertEqual(net.view(16), ([], bv.WifiLog.WAITING))
            with open(os.path.join(d, "wlan.log"), "w") as f:
                f.write("21:00:00.123 RX mgmt 2 b000\n21:00:01.000 RX mgmt 2 b0")      # the second line unfinished
            net.poll()
            self.assertEqual(net.view(16)[1], "wifi   1 packets   live")
            with open(os.path.join(d, "wlan.log"), "a") as f:
                f.write("00\n")
            net.poll()
            net.poll()
            self.assertEqual([r[0] for r in net.view(16)[0]], ["21:00:00.123", "21:00:01.000"])
            with open(os.path.join(d, "wlan.log"), "w") as f:                          # started again: read again
                f.write("21:05:00.000 TX mgmt 2 b000\n")
            net.poll()
            self.assertEqual(net.view(16)[0][-1][:2], ("21:05:00.000", "TX"))


def frame(kind, payload):
    return struct.pack(">IB", len(payload), kind) + payload


class Monitor(unittest.TestCase):
    """The monitor tab's reader of the camera-board model's socket stream."""
    BUS = bytes.fromhex(Usb.FRAME)

    def test_frames_become_rows_with_their_direction(self):
        net = bv.A350Log(run="/nonexistent")
        ping = eth(AP, STA, 0x0800, udp((192, 168, 123, 2), 40000, (192, 168, 123, 1), 9007, b"ucp:sync"))
        self.assertTrue(net.feed(frame(2, self.BUS) + frame(4, self.BUS) + frame(1, ping) + frame(0, ping)))
        rows = net.view(16)[0]
        self.assertEqual([(r[1], r[2], r[3]) for r in rows],
                         [("RX", "46", "XCHIP"), ("TX", "46", "XCHIP"), ("TX", str(len(ping)), "UCP"), ("RX", str(len(ping)), "UCP")])
        self.assertRegex(rows[0][0], r"^\d\d:\d\d:\d\d\.\d{3}$")
        self.assertEqual(net.view(16)[1], "A350 link   4 packets   live")

    def test_a_frame_split_across_reads(self):
        net, data = bv.A350Log(run="/nonexistent"), frame(3, self.BUS) + frame(5, self.BUS)
        for i in range(0, len(data), 7):
            self.assertTrue(net.feed(data[i:i + 7]))
        self.assertEqual([r[1] for r in net.view(16)[0]], ["RX", "TX"])

    def test_a_stream_that_is_not_the_monitors_is_given_up(self):
        net = bv.A350Log(run="/nonexistent")
        self.assertFalse(net.feed(frame(2, self.BUS) + b"\xff\xff\xff\xff\x00"))      # an impossible length
        self.assertEqual(len(net.rows), 1)                                              # what came before it is kept
        self.assertFalse(bv.A350Log(run="/nonexistent").feed(frame(9, b"x")))            # an unknown kind

    def test_it_attaches_to_the_socket_and_waits_without_one(self):
        d = tempfile.mkdtemp(dir="/tmp")              # a short path: unix socket names are limited in length
        try:
            net = bv.A350Log(run=d)
            net.poll()
            self.assertEqual(net.view(16), ([], bv.A350Log.WAITING))
            srv = socket.socket(socket.AF_UNIX)
            srv.bind(os.path.join(d, "a350mon.sock")); srv.listen(1)

            def model():
                c, _ = srv.accept()
                c.sendall(frame(2, self.BUS)); c.close()
            threading.Thread(target=model, daemon=True).start()
            net.use()                                 # its tab is showing
            net.poll()                                # returns when the model closes
            self.assertEqual(net.view(16)[0][0][3:], ("XCHIP", "/rpc/hms/report/req  seq 18  5 B: 0101000000"))
            srv.close()
        finally:
            shutil.rmtree(d)


class Console(unittest.TestCase):
    def test_a_kernel_line(self):
        self.assertEqual(bv.console_rows("[   28.370059] vin sensor: flow_id 1 sif_frame_id 415"),
                         [("28.370", "", "", "kernel", "vin sensor: flow_id 1 sif_frame_id 415")])

    def test_a_programs_line_is_from_that_program(self):
        ln = "[   29.740507] 1970-01-01T00:00:29.728073Z  INFO md_hmsd::router: ASSERT control::pnc_wheel_check_failed inst=wheels(0) sev=Error"
        self.assertEqual(bv.console_rows(ln), [("29.741", "", "", "md_hmsd", "ASSERT control::pnc_wheel_check_failed inst=wheels(0) sev=Error")])
        ln = "[   30.000000] 1970-01-01T00:00:30.0Z  WARN md_control: late tick"
        self.assertEqual(bv.console_rows(ln)[0][3:], ("md_control", "WARN late tick"))

    def test_colour_codes_and_empty_lines_go(self):
        self.assertEqual(bv.console_rows("\x1b[1;31m[    1.000000] red\x1b[0m\r"), [("1.000", "", "", "kernel", "red")])
        self.assertEqual(bv.console_rows("  \r"), [])
        self.assertEqual(bv.console_rows("login: "), [("", "", "", "", "login:")])

    def test_full_width_text_wraps_by_what_it_takes_up(self):
        self.assertEqual(bv.wrap("电机在" * 4, 10), ["电机在电机", "在电机在电", "机在"])
        self.assertEqual(bv.wrap("abcdef", 4), ["abcd", "ef"])
        self.assertEqual(bv.wrap("", 4), [""])

    def test_no_control_character_reaches_a_row(self):
        """A carriage return inside a row was drawn as a line break, below the panel's last row."""
        self.assertEqual(bv.console_rows("[    1.000000] a\x08b\tc\x0b\u2028d")[0][4], "ab    cd")
        self.assertEqual(bv.text_lines(b"one\r\ntwo\rINIT: no more processes\n"), ["one", "two", "INIT: no more processes", ""])

    def test_a_long_line_continues_on_more_rows(self):
        rows = bv.console_rows("[    2.000000] " + "x" * 200, wide=82)
        self.assertEqual([len(r[4]) for r in rows], [82, 82, 36])
        self.assertEqual([r[0] for r in rows], ["2.000", "", ""])

    def test_the_file_is_followed_from_its_last_part(self):
        with tempfile.TemporaryDirectory() as d:
            net, path = bv.ConsoleLog(run=d), os.path.join(d, "uart0.log")
            net.poll()
            self.assertEqual(net.view(16), ([], bv.ConsoleLog.WAITING))
            net.FIRST = 40
            with open(path, "w") as f:
                f.write("[    1.000000] old line that is far back\n[    2.000000] cut in the mid" + "dle\n[    3.000000] last\n[    4.0")
            net.poll()
            self.assertEqual([r[0] for r in net.view(16)[0]], ["3.000"])          # only whole lines from the last part
            with open(path, "a") as f:
                f.write("00000] four\n")
            net.poll()
            self.assertEqual(net.view(16)[0][-1], ("4.000", "", "", "kernel", "four"))
            with open(path, "w") as f:                                           # the board restarted: a new file
                f.write("[    0.100000] boot\n")
            net.poll()
            self.assertEqual(net.view(16)[0][-1][4], "boot")


class Emulator(unittest.TestCase):
    def test_kinds(self):
        for line, kind in (("dma 0x7932d74000 ch2: the guest took the interrupt 32 ms after it was raised", "stall"),
                           ("hv_gic_set_spi(115, 1) took 20 ms", "stall"),
                           ("slow timer callback 17 ms (on cpu <= 0 ms, asleep for the BQL 0 ms): x5_axi_pace", "stall"),
                           ("\x1b[1;97;41m ZERO-FILL \x1b[0m md_usb ch0 OUT with no A350 md_relay attached", "model"),
                           ("            1  regs 0x20550118: unmodelled register, never written, read as 0", "model"),
                           ("x5 BL2: AB_SELECT: Attempting slot b", "qemu")):
            (row,) = bv.emulator_rows(line, wide=120)
            self.assertEqual(row[3], kind, line)
            self.assertRegex(row[0], r"^\d\d:\d\d:\d\d$")
        self.assertEqual(bv.emulator_rows("hv_gic_set_spi(115, 1) took 20 ms")[0][4], "hv_gic_set_spi(115, 1) took 20 ms")
        self.assertEqual(bv.emulator_rows(" \r"), [])

    def test_the_file_is_followed(self):
        with tempfile.TemporaryDirectory() as d:
            net = bv.EmulatorLog(run=d)
            net.poll()
            self.assertEqual(net.view(16), ([], bv.EmulatorLog.WAITING))
            with open(os.path.join(d, "qemu.out"), "w") as f:
                f.write("hv_gic_set_spi(115, 1) took 20 ms\nx5 BL2: slot a\rpartial")
            net.poll()
            self.assertEqual([r[3] for r in net.view(16)[0]], ["stall", "qemu"])
            self.assertEqual(net.view(16)[1], "qemu.out   2 lines   live")


class View(unittest.TestCase):
    def log(self, n):
        net = bv.PacketLog()
        net.add([(str(i), "RX", "1", "", "") for i in range(n)])
        return net

    def test_it_follows_the_newest(self):
        net = self.log(40)
        self.assertEqual([r[0] for r in net.view(16)[0]], [str(i) for i in range(24, 40)])
        self.assertIn("live", net.view(16)[1])

    def test_scrolling_back_and_to_the_ends(self):
        net = self.log(40)
        net.scroll(10)
        self.assertEqual(net.view(16)[0][-1][0], "29")
        net.add([("40", "RX", "1", "", "")])    # new packets do not move a scrolled-back view
        self.assertEqual(net.view(16)[0][-1][0], "29")
        net.scroll(1000)                       # no further than the oldest
        self.assertEqual([r[0] for r in net.view(16)[0]], [str(i) for i in range(16)])
        net.scroll(-1000)                      # and back to following
        self.assertEqual(net.view(16)[0][-1][0], "40")
        self.assertEqual(net.back, 0)

    def test_fewer_packets_than_rows(self):
        net = self.log(3)
        net.scroll(5)
        self.assertEqual(len(net.view(16)[0]), 3)

    def test_a_groups_label_stays_on_the_top_row(self):
        """Lines that share a time and source are one group: the label shows once, and stays on the top row while
        the group's lines scroll through it, until the next group's first line reaches the top."""
        net = bv.TextLog()
        net.add(bv.console_rows("[    1.000000] before"))
        for i in range(4):
            net.add(bv.console_rows(f"[   16.403000] line {i}"))            # one group of four
        net.add(bv.console_rows("no time of its own"))                      # belongs to the label before it
        net.add(bv.console_rows("[   17.000000] after"))
        label = lambda r: r[:4]
        rows, _ = net.view(16)
        self.assertEqual([label(r) for r in rows],
                         [("1.000", "", "", "kernel"), ("16.403", "", "", "kernel")] + [("", "", "", "")] * 4 + [("17.000", "", "", "kernel")])
        self.assertEqual([r[4] for r in rows], ["before", "line 0", "line 1", "line 2", "line 3", "no time of its own", "after"])
        for back, top_text in ((0, "line 2"), (1, "line 1"), (2, "line 0")):        # three views inside the group
            net.back = back
            rows, _ = net.view(4)
            self.assertEqual((rows[0][4], label(rows[0])), (top_text, ("16.403", "", "", "kernel")))     # no line is hidden
            self.assertEqual([label(r) for r in rows[1:3 - back]], [("", "", "", "")] * (2 - back))
        net.back = 0
        rows, _ = net.view(2)                       # the group's last line on top, then the next group
        self.assertEqual([(label(r), r[4]) for r in rows],
                         [(("16.403", "", "", "kernel"), "no time of its own"), (("17.000", "", "", "kernel"), "after")])
        rows, _ = net.view(1)                       # the next group's first line has reached the top: its label now
        self.assertEqual(label(rows[0]), ("17.000", "", "", "kernel"))

    def test_a_long_lines_label_stays_while_its_rows_scroll(self):
        net = bv.TextLog()
        net.add(bv.console_rows("[    2.000000] " + "a" * 82 + "b" * 82 + "c" * 82, wide=82))
        net.add(bv.console_rows("[    3.000000] next"))
        net.back = 1
        rows, _ = net.view(1)
        self.assertEqual(rows, [("2.000", "", "", "kernel", "c" * 82)])
        self.assertEqual([r[0] for r in net.view(16)[0]], ["2.000", "", "", "3.000"])

    def test_a_packets_label_stays_over_its_messages(self):
        """A packet's time, direction and length are its label; the protocol is each message's own."""
        net = bv.PacketLog()
        net.add(bv._rows("21:00:00.000", "RX", 90, [("ZENOH", "declare #1 = a"), ("ZENOH", "declare #2 = b"), ("CMD", "c")]))
        net.add(bv._rows("21:00:00.000", "RX", 90, [("UCP", "another packet, same time and size")]))
        rows, _ = net.view(16)
        self.assertEqual([r[:3] for r in rows], [("21:00:00.000", "RX", "90"), ("", "", ""), ("", "", ""), ("21:00:00.000", "RX", "90")])
        net.back = 1
        rows, _ = net.view(1)
        self.assertEqual(rows, [("21:00:00.000", "RX", "90", "CMD", "c")])

    def test_a_tab_keeps_its_place_and_a_click_on_the_showing_tab_goes_to_the_newest(self):
        o = bv.Overlay.__new__(bv.Overlay)                 # the click handler alone, without a window
        o.nets, o.chose, o.bus_tab, o.scrolled, o.next_ui = {1: self.log(40), 3: self.log(40)}, None, 1, 0.4, 9.
        o.nets[1].scroll(10); o.nets[3].scroll(25)
        o.pick(3)                                          # switching: both keep their places (and their stars)
        self.assertEqual((o.bus_tab, o.nets[3].back, o.nets[1].back, o.scrolled), (3, 25, 10, 0.))
        o.pick(3)                                          # the tab already showing: to the newest
        self.assertEqual((o.nets[3].back, o.nets[3].following, o.nets[1].back), (0, True, 10))
        o.pick(1)
        self.assertEqual(o.nets[1].back, 10)
        o.pick(0)                                          # the firmware bus has no list
        o.pick(0)
        self.assertEqual(o.bus_tab, 0)

    def test_the_count_is_of_all_packets_read_not_only_those_kept(self):
        net = self.log(bv.PacketLog.CAP + 10)
        self.assertEqual(len(net.rows), bv.PacketLog.CAP)
        self.assertIn(f"{bv.PacketLog.CAP + 10} packets", net.view(16)[1])


class Blackbox(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        os.makedirs(os.path.join(self.dir.name, "blackbox"))
        name = base64.b64encode(b"md_relay" + bytes(8)).decode()
        lines = []
        for i in range(30):                                  # a high-rate topic, with two rare ones in it
            lines.append({"t": 20 + i / 10, "topic": "/status/control/status", "schema": "md.ControlStatus",
                          "msg": {"data": {"timestamp_ns": str(i), "actual_state": i, "pitch": 0.123456789, "gains": [1.0, 2.0]}}})
            if i == 10:
                lines.append({"t": 21.05, "topic": "/cmd/motion/play_cmd", "schema": "md.MotionPlayCmd",
                              "msg": {"data": {"motion_id": 203, "action": 1, "process_name": name, "who": {"pid": 7}}}})
            if i == 20:
                lines.append({"t": 22.05, "topic": "/bad", "schema": "x", "error": "no schema", "hex": "00ff"})
        self.write("sortie_0001.ndjson", [{"t": 1.0, "topic": "/old", "schema": "x", "msg": {}}])
        self.write("sortie_0002.ndjson", lines)
        self.box = bv.BlackboxLog(run=self.dir.name)
        self.box.poll()
        self.box.scroll(1000)                                # these tests start from the recording's first message

    def tearDown(self):
        self.dir.cleanup()

    def write(self, name, objs):
        with open(os.path.join(self.dir.name, "blackbox", name), "w") as f:
            for o in objs:
                f.write(json.dumps(o, separators=(",", ":")) + "\n")

    def test_it_opens_at_the_end_and_is_starred_when_scrolled_away(self):
        self.box = bv.BlackboxLog(run=self.dir.name)
        self.box.poll()
        self.assertEqual(self.box.view(4)[0][-1][0], "22.900")
        self.assertTrue(self.box.following)
        self.box.scroll(1)
        self.box.view(4)
        self.assertFalse(self.box.following)
        self.box.click_head(100)                             # the list of topics is not a place in the recording
        self.assertTrue(self.box.following)

    def test_the_newest_recording_one_line_a_message(self):
        rows, status = self.box.view(4)
        self.assertEqual(status, "sortie_0002   32 messages, 3 topics")
        self.assertEqual(rows[0], ("20.000", "", "", "/status/control/status", "actual_state=0 pitch=0.1235 gains=[1 2]"))
        self.assertEqual([r[0] for r in rows], ["20.000", "20.100", "20.200", "20.300"])

    def test_no_recording_yet(self):
        with tempfile.TemporaryDirectory() as d:
            box = bv.BlackboxLog(run=d)
            box.poll()
            self.assertEqual(box.view(4), ([], bv.BlackboxLog.WAITING))

    def test_text_fields_and_undecoded_lines(self):
        self.assertEqual(bv.as_text(base64.b64encode(b"md_relay" + bytes(8)).decode()), "md_relay")
        for not_text in ("abcd", "577041015171400680", base64.b64encode(b"\x01\x02\x00\x00").decode(), 5, "", "AAAA"):
            self.assertIsNone(bv.as_text(not_text) or None, not_text)
        self.box.scroll(-11)                                 # down to the play command
        rows, _ = self.box.view(2)
        self.assertEqual(rows[0][3:], ("/cmd/motion/play_cmd", "motion_id=203 action=1 process_name='md_relay' who={…"))     # cut to the column
        self.assertEqual(bv.message_line(self.box.load(self.box.shown[11])["msg"]), "motion_id=203 action=1 process_name='md_relay' who={pid=7}")
        self.box.scroll(-11)
        self.assertEqual(self.box.view(1)[0][0][3:], ("/bad", "not decoded: no schema"))

    def test_a_click_on_a_topic_shows_only_it_and_again_all(self):
        self.box.scroll(-9)                                  # the play command is the third row in view
        self.assertEqual(self.box.view(4)[0][2][3], "/cmd/motion/play_cmd")
        self.box.click(2, 100)
        rows, status = self.box.view(4)
        self.assertEqual((len(rows), rows[0][0], status), (1, "21.050", "sortie_0002   /cmd/motion/play_cmd (1)"))
        self.box.click(0, 100)
        rows, status = self.box.view(4)
        self.assertEqual(status, "sortie_0002   32 messages, 3 topics")
        self.assertEqual(rows[0][0], "21.050")               # back among all topics, at the same message

    def test_a_click_on_a_message_opens_it_and_again_closes_it(self):
        self.box.scroll(-11)
        self.box.view(8)                                     # a click is on a row of the view last drawn
        self.box.click(0, 400)
        rows, _ = self.box.view(8)
        self.assertEqual(rows[0][4][:2], "▾ ")
        self.assertEqual([r[4] for r in rows[1:8]], ["schema md.MotionPlayCmd", "data:", "  motion_id: 203", "  action: 1",
                                                     "  process_name: 'md_relay'", "  who:", "    pid: 7"])
        self.assertEqual([r[0] for r in rows[1:8]], [""] * 7)
        self.box.view(8)
        self.box.click(3, 400)                               # a click on one of its own rows does nothing
        self.assertEqual(len(self.box.detail), 7)
        self.box.click(0, 400)
        self.assertEqual((self.box.open, self.box.view(2)[0][1][0]), (None, "21.100"))

    def test_the_levels_above_the_top_row_stay_on_top(self):
        """Scrolling down an opened message: the top row carries the message's time and topic, and the keys that
        enclose the rows at the top keep the first rows, one a level; a level goes when its last row has gone by."""
        self.box.scroll(-11)
        self.box.view(8)
        self.box.click(0, 400)
        text = lambda n: [r[4] for r in self.box.view(n)[0]]
        head = ("21.050", "", "", "/cmd/motion/play_cmd")
        blank = ("", "", "", "")
        self.box.scroll(-3)                                  # the top is the message's third row, inside data
        rows, _ = self.box.view(3)
        self.assertEqual([r[:4] for r in rows], [head, blank, blank])        # time and topic have not scrolled off
        self.assertEqual(text(3), ["data:", "  action: 1", "  process_name: 'md_relay'"])
        self.box.scroll(-3)                                  # two levels deep: data > who > pid
        rows, _ = self.box.view(3)
        self.assertEqual(rows[0][:4], head)
        self.assertEqual(text(3)[:2], ["data:", "  who:"])
        self.assertEqual(rows[2][0], "21.100")               # the next message follows the last field
        self.box.scroll(-2)                                  # past the message: nothing of it is held any more
        self.assertEqual([r[0] for r in self.box.view(3)[0]], ["21.100", "21.200", "21.300"])
        self.assertEqual(bv.parents([1, 1, 2, 2, 3, 2, 1]), [None, None, 1, 1, 3, 1, None])

    def test_the_list_of_topics(self):
        self.box.scroll(-15)
        at = self.box.view(4)[0][0][0]
        self.box.click_head(400)                             # a click on the MESSAGE heading does nothing
        self.assertFalse(self.box.listing)
        self.box.click_head(100)
        rows, status = self.box.view(8)
        self.assertEqual(status, "sortie_0002   3 topics   click one for its messages")
        self.assertEqual([(r[0], r[3], r[4]) for r in rows],
                         [("32", "● all topics", ""), ("1", "  /bad", "x"), ("1", "  /cmd/motion/play_cmd", "md.MotionPlayCmd"),
                          ("30", "  /status/control/status", "md.ControlStatus")])
        self.box.click_head(100)                             # away again: back where it was
        self.assertEqual(self.box.view(4)[0][0][0], at)
        self.box.click_head(100)
        self.box.view(8)
        self.box.click(2, 100)                               # pick the play command
        rows, status = self.box.view(8)
        self.assertEqual((status, [r[0] for r in rows]), ("sortie_0002   /cmd/motion/play_cmd (1)", ["21.050"]))
        self.box.click_head(100)
        self.assertEqual(self.box.view(8)[0][2][3], "● /cmd/motion/play_cmd")       # the one showing is marked
        self.assertEqual(self.box.view(8)[0][0][3], "  all topics")
        self.box.click(0, 100)                               # all topics
        self.assertEqual(self.box.view(1)[1], "sortie_0002   32 messages, 3 topics")

    def test_scrolling_stays_inside_the_recording_and_a_new_file_is_taken(self):
        self.box.scroll(1000)
        self.assertEqual(self.box.view(4)[0][0][0], "20.000")
        self.box.scroll(-1000)
        self.assertEqual(self.box.view(4)[0][-1][0], "22.900")
        self.write("sortie_0003.ndjson", [{"t": 5.5, "topic": "/new", "schema": "x", "msg": {"a": 1}}])
        self.box.poll()
        self.assertEqual(self.box.view(4), ([("5.500", "", "", "/new", "a=1")], "sortie_0003   1 messages, 1 topics"))


class OnlyTheTabShowing(unittest.TestCase):
    """A tab that is not the one showing reads nothing, parses nothing and holds no socket."""

    def wait(self, what, seconds=3.):
        end = time.time() + seconds
        while time.time() < end and not what():
            time.sleep(0.05)
        return what()

    def test_a_file_tab_reads_only_while_it_is_used(self):
        with tempfile.TemporaryDirectory() as d:
            with open(os.path.join(d, "uart0.log"), "w") as f:
                f.write("[    1.000000] one\n")
            log = bv.ConsoleLog(run=d)
            log.start()
            time.sleep(0.7)
            self.assertEqual((len(log.rows), log.at), (0, None))          # never shown: the file was not opened
            log.use()
            self.assertTrue(self.wait(lambda: len(log.rows) == 1))
            time.sleep(bv.PacketLog.AWAKE + 0.4)                          # the tab was left
            with open(os.path.join(d, "uart0.log"), "a") as f:
                f.write("[    2.000000] two\n")
            time.sleep(0.7)
            self.assertEqual(len(log.rows), 1)                            # not read while it is not showing
            log.use()                                                     # shown again: it goes on from where it stopped
            self.assertTrue(self.wait(lambda: [r[2][0] for r in log.rows] == ["one", "two"]))

    def test_the_monitor_lets_its_socket_go_when_its_tab_is_left(self):
        d = tempfile.mkdtemp(dir="/tmp")
        try:
            srv = socket.socket(socket.AF_UNIX)
            srv.bind(os.path.join(d, "a350mon.sock")); srv.listen(2)
            srv.settimeout(0.6)
            net = bv.A350Log(run=d)
            net.start()
            with self.assertRaises(socket.timeout):                       # never shown: it does not attach
                srv.accept()
            net.use()
            srv.settimeout(3)
            c, _ = srv.accept()                                           # shown: it attaches
            c.sendall(frame(2, bytes.fromhex(Usb.FRAME)))
            self.assertTrue(self.wait(lambda: len(net.rows) == 1))
            c.settimeout(bv.PacketLog.AWAKE + 2)                          # not used any more: it closes its end
            self.assertEqual(c.recv(1), b"")
            c.close(); srv.close()
        finally:
            shutil.rmtree(d)

    def test_the_console_can_still_read_a_tab_that_is_not_showing(self):
        with tempfile.TemporaryDirectory() as d:
            with open(os.path.join(d, "uart0.log"), "w") as f:
                f.write("[    1.000000] one\n")
            log = bv.ConsoleLog(run=d)
            log.catch_up()                                                # what tail and grep call first
            self.assertEqual(len(log.last(5)), 1)


class Width(unittest.TestCase):
    """No row runs past the panel's right edge: lines are wrapped, and packets cut, to what the column holds."""

    def test_the_columns_hold_what_the_font_measures(self):
        import hud
        w = hud.width("0" * 100, 9, mono=True) / 100
        for at in (hud.TEXT_AT[3], hud.PACKET_AT[3], bv.SysLog.AT[3], bv.BlackboxLog.TOPIC_X - hud.PANEL_PAD):
            n = hud.chars(at)
            self.assertLessEqual(hud.PANEL_PAD + at + n * w, hud.PANEL_W - hud.PANEL_PAD, at)          # n fit
            self.assertGreater(hud.PANEL_PAD + at + (n + 1) * w, hud.PANEL_W - hud.PANEL_PAD, at)      # one more would not

    def test_every_text_tab_wraps_to_its_column(self):
        import hud
        long = "x" * 400
        for rows, at in ((bv.console_rows("[    1.000000] " + long), hud.TEXT_AT[3]), (bv.emulator_rows(long), hud.TEXT_AT[3]),
                         (bv.link_rows("[imu] " + long), hud.TEXT_AT[3]),
                         (bv.syslog_rows("01-01 08:30:36.909 W/CTL     ( 1244): " + long), bv.SysLog.AT[3])):
            self.assertGreater(len(rows), 4)
            self.assertEqual(max(len(r[4]) for r in rows), hud.chars(at))
            self.assertEqual("".join(r[4] for r in rows), long)                # and nothing is lost in the wrapping


class Syslog(unittest.TestCase):
    CTL = "01-01 08:30:36.909 W/CTL     ( 1244): [X5] [1970-01-01 08:30:36.900353] [1836900] |motor_comm_manager.cc: 417]  [ttyS2] Queue accumulation 174 > 104 (will drain all frames)"
    FN = "01-01 08:30:37.100 I/MD_FUNCTION_V2( 1272): I/MD_FUNCTION_V2 [X5] [1970-01-01 08:30:37.099000] [1837099] |rc.cc: 88]  [on_joystick_uwb] accepted baseline: endpoint=0"

    def test_a_line_is_time_level_tag_and_what_it_says(self):
        self.assertEqual(bv.syslog_rows(self.CTL, wide=200),
                         [("08:30:36.909", "W", "", "CTL", "motor_comm_manager.cc:417 [ttyS2] Queue accumulation 174 > 104 (will drain all frames)")])
        self.assertEqual(bv.syslog_rows(self.FN, wide=200),
                         [("08:30:37.100", "I", "", "MD_FUNCTION_V2", "rc.cc:88 [on_joystick_uwb] accepted baseline: endpoint=0")])

    def test_only_what_has_exactly_the_repeated_form_is_taken_off(self):
        plain = bv.syslog_rows("01-01 08:30:36.909 I/SYS     ( 1200): [MOTION_JUMP] 触发原地跳 (jump_cmd=1)", wide=200)
        self.assertEqual(plain, [("08:30:36.909", "I", "", "SYS", "[MOTION_JUMP] 触发原地跳 (jump_cmd=1)")])
        kept = bv.syslog_rows("01-01 08:30:36.909 I/SYS     ( 1200): [X5] not a stamp | a: b] c", wide=200)[0][4]
        self.assertEqual(kept, "[X5] not a stamp | a: b] c")
        self.assertEqual(bv.syslog_rows("01-01 08:30:36.909 W/        (  900): no tag here", wide=200)[0][1:4], ("W", "", ""))
        self.assertEqual(bv.syslog_rows("[syslog 08:30:00] following /blackbox/log/sortie_0110/system/usr/message", wide=200),
                         [("", "", "", "", "[syslog 08:30:00] following /blackbox/log/sortie_0110/system/usr/message")])
        self.assertEqual(bv.syslog_rows("  "), [])

    def feed(self):
        log = bv.SysLog(run="/nonexistent")
        for i in range(30):
            log.add(bv.syslog_rows(self.CTL.replace("36.909", f"36.{100 + i}")))
            if i % 10 == 0:
                log.add(bv.syslog_rows(self.FN.replace("37.100", f"37.{100 + i}")))
        log.add(bv.syslog_rows("01-01 08:30:38.000 I/SYS     ( 1200): [MOTION_JUMP] jump"))
        return log

    def test_the_tags_are_listed_with_their_counts_and_hidden_by_a_click(self):
        log = self.feed()
        self.assertIn("all tags   live", log.view(16)[1])
        log.click_head(400)                                  # a click on the LINE heading does nothing
        self.assertFalse(log.listing)
        log.click_head(100)
        rows, status = log.view(16)
        self.assertEqual([(r[0], r[3], r[4]) for r in rows],
                         [("34", "all tags", ""), ("30", "CTL", "shown: click to hide"),
                          ("3", "MD_FUNCTION_V2", "shown: click to hide"), ("1", "SYS", "shown: click to hide")])
        log.click(1, 100)                                    # hide the one that drowns the rest
        self.assertEqual(log.view(16)[0][1][4], "hidden: click to show")
        log.click_head(100)
        rows, status = log.view(16)
        self.assertEqual([r[3] for r in rows if r[3]], ["MD_FUNCTION_V2", "MD_FUNCTION_V2", "MD_FUNCTION_V2", "SYS"])
        self.assertIn("1 tags hidden", status)
        self.assertEqual(len(log.rows) > 34, True)           # the hidden lines are still kept
        log.click_head(100); log.view(16); log.click(0, 100); log.click_head(100)      # "all tags": every one again
        self.assertIn("all tags", log.view(16)[1])
        self.assertEqual(log.hidden, set())

    def test_a_click_on_a_lines_tag_shows_that_tag_alone(self):
        log = self.feed()
        rows, _ = log.view(16)
        self.assertEqual(rows[-1][3], "SYS")
        log.click(15, 100)
        rows, status = log.view(16)
        self.assertEqual(([r[3] for r in rows], "only SYS" in status), (["SYS"], True))
        log.click(0, 400)                                    # a click on the line's text does nothing
        self.assertEqual(log.one, "SYS")
        log.click(0, 100)
        self.assertIsNone(log.one)

    def test_a_jump_is_found_among_the_queue_warnings(self):
        """The lines a Space press left in the robot's log (as the board wrote them), two in three hundred."""
        jump = ["01-01 08:32:33.080 I/UWB     ( 1022): [X5] [1970-01-01 08:32:33.080442] [1953080] |    uwb_rc_handler.c: 540]  [MOTION_JUMP] jump_mode 跳变: 0 -> 1",
                "01-01 08:32:33.080 I/UWB     ( 1022): [X5] [1970-01-01 08:32:33.080470] [1953080] |    uwb_rc_handler.c: 549]  [MOTION_JUMP] 触发原地跳 (jump_cmd=1)"]
        log = bv.SysLog(run="/nonexistent")
        for i in range(300):
            log.add(bv.syslog_rows(self.CTL.replace("36.909", f"3{i % 10}.{100 + i}")))
            if i == 150:
                for ln in jump:
                    log.add(bv.syslog_rows(ln))
        self.assertNotIn("UWB", [r[3] for r in log.view(16)[0]])             # drowned: not among the newest rows
        log.click_head(100)
        rows, _ = log.view(16)
        self.assertEqual([(r[0], r[3]) for r in rows[1:]], [("300", "CTL"), ("2", "UWB")])       # the list shows it is there
        log.click(1, 100)                                                    # hide CTL
        log.click_head(100)
        rows, status = log.view(16)
        self.assertEqual([r[4] for r in rows], ["uwb_rc_handler.c:540 [MOTION_JUMP] jump_mode 跳变: 0 -> 1",
                                                "uwb_rc_handler.c:549 [MOTION_JUMP] 触发原地跳 (jump_cmd=1)"])
        self.assertEqual((rows[0][:4], rows[1][:4]), (("08:32:33.080", "I", "", "UWB"), ("", "", "", "")))   # one label for the two
        self.assertEqual(len(log.last(50, has="motion_jump")), 2)            # and the console's grep finds them

    def test_scrolling_is_within_what_is_shown(self):
        log = self.feed()
        log.click_head(100); log.view(16); log.click(1, 100); log.click_head(100)      # CTL hidden: 4 lines shown
        log.scroll(1000)
        rows, status = log.view(2)
        self.assertEqual((rows[0][3], log.back, log.following), ("MD_FUNCTION_V2", 2, False))
        log.scroll(-1000)
        self.assertTrue(log.following)

    def test_it_follows_its_file(self):
        with tempfile.TemporaryDirectory() as d:
            log = bv.SysLog(run=d)
            log.poll()
            self.assertEqual(log.view(16), ([], bv.SysLog.WAITING))
            with open(os.path.join(d, "syslog.log"), "w") as f:
                f.write(self.CTL + "\n" + self.FN + "\n")
            log.poll()
            self.assertEqual([r[3] for r in log.view(16)[0] if r[3]], ["CTL", "MD_FUNCTION_V2"])


class Panels(unittest.TestCase):
    """The bus panel's drawings are made (off screen) the way Overlay.draw asks for them."""
    NAMES = ["firmware bus", "monitor", "wifi", "console", "emulator", "blackbox", "faults", "serial"]

    def test_the_packet_and_text_panels(self):
        import hud
        rows = bv._rows("21:00:00.000", "RX", 90, [("ZENOH", "declare #1 = a"), ("CMD", "c" * 200)])
        a = hud.netlog(self.NAMES, 1, "status", rows, 2)
        b = hud.netlog(self.NAMES, 3, "status", bv.console_rows("[    1.000000] 电机 line"), 2, ("TIME", "", "", "FROM", "LINE"), hud.TEXT_AT)
        c = hud.netlog(self.NAMES, 2, "waiting", [], 2)
        for p in (a, b, c):
            self.assertEqual((p.w, len(p.tab_rects)), (610, len(self.NAMES)))
            self.assertEqual(p.body[3], 14 * hud.NET_ROWS)
            self.assertIsNotNone(p.image)
        self.assertEqual(a.h, c.h)                    # the panel does not change size with what it shows
        self.assertLess(a.tab_rects[-1][0] + a.tab_rects[-1][2], 610)      # the tabs fit the title row

    def test_a_long_status_is_cut_to_the_panel_and_kept_off_the_headings(self):
        import hud
        long = "active: " + ", ".join(f"control::pnc_motor_offline joint({i}) (Fatal)" for i in range(9)) + "  |  md_hmsd   305 events"
        cut = hud.fitted(long, 11, hud.PANEL_W - 2 * hud.PANEL_PAD)
        self.assertTrue(cut.endswith("…") and long.startswith(cut[:-1]))
        self.assertLessEqual(hud.width(cut, 11), hud.PANEL_W - 2 * hud.PANEL_PAD)
        self.assertGreater(hud.width(long[:len(cut) + 1] + "…", 11), hud.PANEL_W - 2 * hud.PANEL_PAD)     # as much as fits
        self.assertEqual(hud.fitted("short", 11, 500), "short")
        p = hud.netlog(self.NAMES, 6, long, [], 2)
        self.assertGreaterEqual(p.head[1], 12 + 20 + hud.STATUS_H)                 # the headings start below the status line

    def test_a_star_on_a_tab_moves_nothing(self):
        import hud
        plain = hud.netlog(self.NAMES, 1, "status", [], 2)
        starred = hud.netlog([n + "*" if i in (1, 3, 5) else n for i, n in enumerate(self.NAMES)], 1, "status", [], 2)
        self.assertEqual(plain.tab_rects, starred.tab_rects)
        self.assertNotEqual(plain.rep.TIFFRepresentation(), starred.rep.TIFFRepresentation())     # and it is drawn

    def test_which_tabs_are_starred(self):
        net = bv.PacketLog()
        self.assertTrue(net.following)                       # nothing yet: nothing to be behind
        net.add([(str(i), "RX", "1", "", "") for i in range(40)])
        net.scroll(5)
        self.assertFalse(net.following)
        net.scroll(-5)
        self.assertTrue(net.following)

    def test_the_firmware_bus_tab_is_its_values_then_a_content_section(self):
        """The same section the other tabs have (headings, rows, a place to scroll), under the values."""
        import hud
        groups = [("BOARD SERIAL LINES", [("ttyS2", "1 cmds", "driving"), ("ttyS3", "1 cmds", "driving")])]
        rows = bv.link_rows("[ttyS7] remote: joystick reports (V0 0x33) every 20 ms")
        p = hud.bus(self.NAMES, 0, "sub", groups, rows, "link log   1 lines   live", 2)
        other = hud.netlog(self.NAMES, 1, "status", [], 2)
        self.assertEqual((p.w, len(p.tab_rects), p.tab_rects), (610, len(self.NAMES), other.tab_rects))
        self.assertEqual(p.body[3], 14 * hud.BUS_ROWS)
        self.assertEqual(p.head[1] + p.head[3], p.body[1])            # the headings sit on the rows, as in the other tabs
        self.assertEqual(other.head[1] + other.head[3], other.body[1])
        self.assertEqual(p.head[1], 12 + 20 + 26 + 16 * 2)            # and the section starts where the values end
        self.assertEqual(other.head[1], 12 + 20 + hud.STATUS_H)       # the other tabs: under their status line
        empty = hud.bus(self.NAMES, 0, "sub", groups, [], "", 2)
        self.assertEqual(empty.h, p.h)                                # the panel does not change size with its log


class LinkLogs(unittest.TestCase):
    def link(self):
        return type("Link", (), {"journal": collections.deque(maxlen=4), "logged": 0})()

    def say(self, link, *lines):
        link.journal.extend(lines)
        link.logged += len(lines)

    def test_a_line_and_where_it_is_from(self):
        (row,) = bv.link_rows("[ttyS7] RC_UWB_0701 0x0701: get-version seq=1 -> fw 26.10.19.52")
        self.assertEqual(row[1:], ("", "", "ttyS7", "RC_UWB_0701 0x0701: get-version seq=1 -> fw 26.10.19.52"))
        self.assertRegex(row[0], r"^\d\d:\d\d:\d\d$")
        self.assertEqual(bv.link_rows("\x1b[1;97;41m ZERO-FILL \x1b[0m version unknown")[0][3:], ("", "ZERO-FILL  version unknown"))
        self.assertEqual(bv.link_rows("[1;97;41m not a tag")[0][3], "")                # a stray colour code is no source
        self.assertEqual(bv.link_rows("  "), [])
        self.assertEqual([len(r[4]) for r in bv.link_rows("[imu] " + "x" * 100, wide=82)], [82, 18])

    def test_each_line_is_taken_once_in_order(self):
        link = self.link()
        log = bv.LinkLog(link)
        log.take()
        self.assertEqual(log.view(8), ([], bv.LinkLog.WAITING))
        self.say(link, "[ttyS2] one", "[ttyS2] two")
        log.take()
        log.take()                                           # nothing new: nothing added
        self.assertEqual([r[4] for r in log.view(8)[0]], ["one", "two"])
        self.say(link, "[ttyS3] three")
        log.take()
        self.assertEqual([r[4] for r in log.view(8)[0]], ["one", "two", "three"])
        self.assertEqual(log.view(8)[1], "link log   3 lines   live")

    def test_more_lines_than_the_link_keeps(self):
        link = self.link()
        log = bv.LinkLog(link)
        self.say(link, *[f"[x] {i}" for i in range(10)])     # the link kept its last 4
        log.take()
        self.assertEqual([r[4] for r in log.view(8)[0]], ["6", "7", "8", "9"])

    def test_it_scrolls_follows_and_is_starred_like_the_other_tabs(self):
        link = self.link()
        link.journal = collections.deque(maxlen=100)
        log = bv.LinkLog(link)
        self.say(link, *[f"[x] {i}" for i in range(30)])
        log.take()
        self.assertTrue(log.following)
        log.scroll(5)
        self.assertEqual((log.following, log.view(8)[0][-1][4]), (False, "24"))
        self.say(link, "[x] 30")
        log.take()
        self.assertEqual(log.view(8)[0][-1][4], "24")        # new lines do not move a scrolled-back view
        log.scroll(-1000)
        self.assertEqual((log.following, log.view(8)[0][-1][4]), (True, "30"))

    def test_the_sources_give_values_and_their_links_keep_the_log(self):
        import beni_firmware as bf
        for cls in (bf.FirmwareSource, bf.BoardSource):
            src = cls.__new__(cls)
            src.link, src.down = None, "not started"
            self.assertEqual(src.bus(), ("not running", [("", [("not started", "", "")])]))


if __name__ == "__main__":
    unittest.main()
