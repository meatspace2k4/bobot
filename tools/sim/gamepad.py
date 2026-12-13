"""A game controller in the app model's hands: a DualSense (PS5), a DualShock 4, an Xbox controller, anything macOS
presents as an extended gamepad. Nothing here is this project's own choice of controls: the phone app already
supports gamepads, and this applies the app's own mapping file to the app's control word.

  The mapping: the app's assets/config/gamepad/xbox_ios.json (in its package under beni-firmware/decomp/ipa_x), the
  "camera" profile. Each entry names a controller element as the app's plugin (xyz.luan/gamepads, on iOS
  GCController) names it, the modifiers held with it, and what it does:
      leftStick - xAxis -> yaw            leftStick - yAxis -> throttle (inverted)
      rightStick - xAxis -> gimbalYaw     rightStick - yAxis -> gimbalPitch
      buttonA -> jump    buttonB -> standUpFold    dpad up/down -> heightUp / heightDown
      a shoulder + dpad -> flipForward / flipBackward / flipLeft / flipRight
  The entries for the app's own screen (record, markHighlight, horn, intercomToggle, settings) are read and named when
  pressed; they do nothing here, there is no screen.

  The controller: GameController.framework, loaded by PyObjC at run time (no extra package), the same framework
  the app's plugin reads on iOS. macOS keeps a controller's state current on a run loop: pump() runs this thread's
  for a moment and is to be called regularly by the thread that made the Gamepad.

ASSUMED, not read from the app's code: the sign of each axis on the control word (stick right = turn right and
gimbal right, stick up = forward and pitch up, after the file's own "invert"), and the height step of a dpad press
(5 mm, inside the word's 0.10 to 0.12 m).
"""
import json
import os
import time

MAPPING = os.path.expanduser("~/Developer/beni-re/beni-firmware/decomp/ipa_x/Payload/Runner.app/Frameworks/"
                             "App.framework/flutter_assets/assets/config/gamepad/xbox_ios.json")
DEAD = 0.08          # a stick nearer its centre than this is at rest
AXES = {"yaw": "ch1", "throttle": "ch0", "gimbalYaw": "ch2", "gimbalPitch": "ch3"}
FLIPS = {"flipForward": 1, "flipBackward": 2, "flipLeft": 3, "flipRight": 4}      # the word's flip_cmd (applink.FLIPS)
SCREEN = ("record", "markHighlight", "horn", "intercomToggle", "settings")


def _dead(v):
    return 0. if abs(v) < DEAD else (v - DEAD * (1 if v > 0 else -1)) / (1 - DEAD)


class Gamepad:
    def __init__(self, profile="camera", mapping=MAPPING, note=print):
        self.note, self.rules = note, json.load(open(mapping))[profile]
        self.GC = self.pad = None
        self.name, self._looked, self.was, self.until = "", -1e9, {}, {}
        import objc, Foundation
        self.F = Foundation
        ns = {}
        objc.loadBundle("GameController", ns, bundle_path="/System/Library/Frameworks/GameController.framework")
        self.GC = ns["GCController"]
        try:
            self.GC.setShouldMonitorBackgroundEvents_(True)      # macOS 11.3 on: read while another app is in front
        except Exception:
            pass

    def pump(self, seconds=0.005):
        self.F.NSRunLoop.currentRunLoop().runUntilDate_(self.F.NSDate.dateWithTimeIntervalSinceNow_(seconds))
        now = time.monotonic()
        if now - self._looked < 1.0:
            return
        self._looked = now                       # a controller may come and go: looked for once a second
        pad, name = None, ""
        for c in self.GC.controllers() or []:
            if c.extendedGamepad() is not None:
                pad, name = c.extendedGamepad(), str(c.vendorName() or c.productCategory() or "controller")
                break
        if name != self.name:
            self.note(f"gamepad: {name or 'none connected'}")
        self.pad, self.name = pad, name

    def element(self, on):
        """An element by the mapping's name -> its value now: an axis -1..1, a trigger 0..1, a button 0 or 1."""
        g = self.pad
        part, _, axis = on.partition(" - ")
        obj = {"leftStick": g.leftThumbstick, "rightStick": g.rightThumbstick, "dpad": g.dpad,
               "leftTrigger": g.leftTrigger, "rightTrigger": g.rightTrigger, "buttonA": g.buttonA, "buttonB": g.buttonB,
               "buttonX": g.buttonX, "buttonY": g.buttonY, "leftShoulder": g.leftShoulder,
               "rightShoulder": g.rightShoulder, "rightThumbstickButton": g.rightThumbstickButton,
               "leftThumbstickButton": g.leftThumbstickButton, "buttonOptions": g.buttonOptions,
               "buttonMenu": g.buttonMenu}[part]()
        if obj is None:
            return 0.
        if axis:
            return float((obj.xAxis() if axis == "xAxis" else obj.yAxis()).value())
        return float(obj.value())

    def apply(self, state, height=None):
        """The controller onto the app's control word (the SDK's ControlState), by the app's mapping. height: a
        function metres -> the word's height field, for the dpad. Returns False with no controller."""
        if self.pad is None:
            return False
        now = time.monotonic()
        axes = dict.fromkeys(AXES, 0.)
        for i, r in enumerate(self.rules):
            try:
                if any(self.element(m) < 0.5 for m in r["mods"]):
                    continue
                v = self.element(r["on"])
            except Exception:                    # the controller left between the look and the read
                self.pad = None
                return False
            do = r["do"]
            if do in AXES:
                if "- " in r["on"]:
                    v = _dead(v) * (-1 if r.get("invert") else 1)
                    if r["on"].endswith("yAxis"):
                        v = -v                   # GCController: up is +1; the app's plugin reports up as -1
                lo, hi = r.get("range", [-1, 1])
                v = lo + (v - (0 if lo == 0 else -1)) * (hi - lo) / (1 if lo == 0 else 2)
                if abs(v) > abs(axes[do]):
                    axes[do] = v
                continue
            hat = r.get("hatDirection")
            down = (v * hat > 0.5) if hat else v > 0.5
            if hat and not r["mods"] and any(self.element(s) > 0.5 for s in ("leftShoulder", "rightShoulder")):
                down = False                     # with a shoulder held the dpad is the flips' entry, not the height's
            was, self.was[i] = self.was.get(i, False), down
            if not down or was:
                continue                         # acts on the press
            if do == "jump":
                state.jump_cmd, self.until["jump_cmd"] = True, now + 0.2           # ten words at 50 a second
            elif do in FLIPS:
                state.flip_cmd, self.until["flip_cmd"] = FLIPS[do], now + 0.18     # nine words
            elif do == "standUpFold":
                state.islock = not state.islock
                self.note(f"gamepad: {'fold' if state.islock else 'stand'} asked")
            elif do in ("heightUp", "heightDown") and height is not None:
                self.h = max(0.10, min(0.12, getattr(self, "h", 0.11) + (0.005 if do == "heightUp" else -0.005)))
                state.height = height(self.h)
                self.note(f"gamepad: height {self.h:.3f} m")
            elif do in SCREEN:
                self.note(f"gamepad: {do} (the app's own screen; nothing to do here)")
        for field, end in list(self.until.items()):
            if now >= end:
                setattr(state, field, False if field == "jump_cmd" else 0)
                del self.until[field]
        for do, field in AXES.items():
            setattr(state, field, max(-1., min(1., axes[do])))
        return True
