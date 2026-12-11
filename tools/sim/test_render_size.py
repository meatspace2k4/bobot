"""The render contexts' offscreen pictures are the size of what they render.
  .venv-sim/bin/python -m unittest tools/sim/test_render_size.py -v"""
import os, sys, unittest
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import mujoco
import beni_sim

XML = """<mujoco><visual><global offwidth="{w}" offheight="{h}"/></visual>
<worldbody><light pos="0 0 3"/><geom type="sphere" size=".2" rgba="1 0 0 1"/></worldbody></mujoco>"""


class SizedRenderer(unittest.TestCase):
    def model(self):
        return mujoco.MjModel.from_xml_string(XML.format(w=beni_sim.OFF_W, h=beni_sim.OFF_H))

    def test_the_models_default_is_the_largest_plain_renderer_in_use(self):
        """soundboard/sim/sim_robot.py makes its camera with plain mujoco.Renderer at its own W x H."""
        import re
        with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "soundboard", "sim", "sim_robot.py")) as f:
            src = f.read()
        w, h = map(int, re.search(r"^W, H, FPS = (\d+), (\d+),", src, re.M).groups())
        self.assertEqual((beni_sim.OFF_W, beni_sim.OFF_H), (w, h))
        self.assertIn("mujoco.Renderer(self.sim.m, H, W)", src)

    def test_a_context_is_made_at_the_size_asked_and_the_model_is_left_as_it_was(self):
        m = self.model()
        d = mujoco.MjData(m)
        mujoco.mj_forward(m, d)
        seen = []
        real = mujoco.Renderer

        class Spy(real):
            def __init__(self, model, height, width):
                seen.append((model.vis.global_.offwidth, model.vis.global_.offheight))       # what the context is given
                super().__init__(model, height, width)
        mujoco.Renderer = Spy
        try:
            small = beni_sim.sized_renderer(m, 360, 480)
            big = beni_sim.sized_renderer(m, 1440, 1920)         # larger than the default: allowed for that one
        finally:
            mujoco.Renderer = real
        self.assertEqual(seen, [(480, 360), (1920, 1440)])
        self.assertEqual((m.vis.global_.offwidth, m.vis.global_.offheight), (beni_sim.OFF_W, beni_sim.OFF_H))
        for r, shape in ((small, (360, 480, 3)), (big, (1440, 1920, 3))):
            r.update_scene(d)
            img = r.render()
            self.assertEqual(img.shape, shape)
            self.assertGreater(int(img[..., 0].max()), 100)      # the red sphere is in the picture
            r.close()

    def test_plain_renderer_above_the_default_is_refused_and_the_model_is_restored_after_a_failure(self):
        m = self.model()
        with self.assertRaises(ValueError):
            mujoco.Renderer(m, beni_sim.OFF_H + 1, beni_sim.OFF_W + 1)

        def boom(model, height, width):
            raise RuntimeError("no context")
        real, mujoco.Renderer = mujoco.Renderer, boom
        try:
            with self.assertRaises(RuntimeError):
                beni_sim.sized_renderer(m, 100, 100)
        finally:
            mujoco.Renderer = real
        self.assertEqual((m.vis.global_.offwidth, m.vis.global_.offheight), (beni_sim.OFF_W, beni_sim.OFF_H))


if __name__ == "__main__":
    unittest.main()
