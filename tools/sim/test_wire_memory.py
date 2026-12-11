"""The board link's process must keep its memory out of macOS's compressor (board_robot.wire_memory).
  .venv-sim/bin/python -m unittest tools/sim/test_wire_memory.py"""
import mmap, os, sys, unittest
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

@unittest.skipUnless(sys.platform == "darwin", "macOS only")
class WireMemory(unittest.TestCase):
    def test_it_wires_what_the_process_has_touched(self):
        import board_robot as br
        buf = mmap.mmap(-1, 256 * mmap.PAGESIZE)
        for i in range(256):
            buf[i * mmap.PAGESIZE] = 1                   # 4 MB touched
        n = br.wire_memory()
        self.assertGreater(n, 256 * mmap.PAGESIZE)       # at least that mapping, and the interpreter's own memory
        again = br.wire_memory()
        self.assertGreaterEqual(again, n - (8 << 20))    # locking twice is harmless and finds the same memory

    def test_untouched_pages_stay_unallocated(self):
        import board_robot as br, resource
        buf = mmap.mmap(-1, 4096 * mmap.PAGESIZE)        # 64 MB reserved, nothing touched
        before = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
        br.wire_memory()
        after = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
        self.assertLess(after - before, 32 << 20)        # wiring did not fault the 64 MB in


if __name__ == "__main__":
    sys.path.insert(0, HERE)
    unittest.main()
