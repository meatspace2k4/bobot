"""The network-log tab: its packet decoding (netdecode) and its scrolling view.
  .venv-sim/bin/python -m unittest tools/sim/test_netlog.py -v"""
import os, sys, tempfile, unittest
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

    def test_app_link_log_is_preferred_and_restarts_with_the_file(self):
        self.write("a350dev.log", f"20:34:54   [md_usb] ch0 OUT 46 B: {Usb.FRAME}\n")
        self.write("applink.log", "20:33:55.672 TX 8 7563703a73796e63\n")
        self.net.poll(self.pos)
        self.assertEqual([r[3:] for r in self.net.rows], [("UCP", "handshake: sync")])
        self.assertEqual(self.net.view(16)[1].split("   ")[0], "app link")
        self.write("applink.log", "20:40:00.000 RX 7 7563703a61636b\n", "w")     # started again: a shorter file
        self.net.poll(self.pos)
        self.assertEqual(self.net.rows[-1][3:], ("UCP", "handshake: ack"))


if __name__ == "__main__":
    unittest.main()
