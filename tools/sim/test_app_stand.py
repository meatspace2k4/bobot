"""The viewer's Stand item runs the app's stand request (x5emu lab/applink.py --stand) and nothing else; one at a time.
  .venv-sim/bin/python -m unittest tools/sim/test_app_stand.py -v"""
import os, sys, tempfile, time, unittest
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import beni_view as bv


class AppStand(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.mkdtemp()
        os.makedirs(os.path.join(self.dir, "lab"))
        self.out = os.path.join(self.dir, "argv")
        with open(os.path.join(self.dir, "lab", "applink.py"), "w") as f:   # stands in for applink: records its argv
            f.write("import sys, time, os\nopen(%r, 'w').write(' '.join(sys.argv[1:]) + ' ' + os.getcwd())\n"
                    "time.sleep(float(sys.argv[sys.argv.index('--hold') + 1]))\n" % self.out)
        self.old, bv.X5EMU = bv.X5EMU, self.dir
        bv._app_stand[0] = None

    def tearDown(self):
        p = bv._app_stand[0]
        if p is not None and p.poll() is None:
            p.kill()
        bv.X5EMU = self.old

    def test_runs_applink_stand_in_x5emu(self):
        self.assertIn("applink --stand", bv.app_stand(hold=1))
        bv._app_stand[0].wait(5)
        argv = open(self.out).read().split()
        self.assertEqual(argv[:3], ["--stand", "--hold", "1"])
        self.assertEqual(os.path.realpath(argv[3]), os.path.realpath(self.dir))

    def test_one_at_a_time(self):
        bv.app_stand(hold=3)
        self.assertIn("already open", bv.app_stand(hold=3))

    def test_missing_tool_is_said(self):
        bv.X5EMU = os.path.join(self.dir, "nowhere")
        self.assertIn("not found", bv.app_stand())


if __name__ == "__main__":
    unittest.main()
