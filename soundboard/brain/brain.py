#!/usr/bin/env python3
"""Brain sidecar: a small language model on this Mac (Qwen2.5 3B, 4-bit, MLX) that decides what Beni does next.

It never drives. It picks one of the options the server offers, and the server acts on the pick:
  POST /command  {text, places: [names]}                      -> {intent, goal, person}
       what a typed command asks for: seek | stand | sit | stop | none; for seek, the goal in the sentence's
       own words (anyone, anything, anywhere) and whether it is a person
  POST /decide   {goal, sees, options: [{key, text}], history} -> {choice, why}
       where to go next while looking for the goal; `sees` carries Jev's levels for the current picture

An answer that is not valid JSON, or names an option that was not offered, is returned as HTTP 422 with
the model's text, never replaced by a default.
"""
import argparse, json, re, threading, time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from mlx_lm import load, generate

MODEL = "mlx-community/Qwen2.5-3B-Instruct-4bit"
LOCK = threading.Lock()

COMMAND_SYSTEM = """You turn one sentence said to a small home robot called Beni into a command.
Reply with JSON only: {"intent": "...", "goal": "..."}
intent is one of:
  seek   the robot should go to, find, look for or check on someone, something or somewhere
  sit    the sentence says to sit, sit down, lie down or rest
  stand  the sentence says to stand, stand up or get up
  stop   the robot should stop what it is doing
  none   anything else
goal is who, what or where the robot should get to: the sentence's own words for it, whole, as a noun phrase with
no verb and no "to" in front ("" unless intent is seek)."""

KIND_SYSTEM = """A sentence said to a small home robot sends it to find or go to something. What kind of thing is that?
Reply with JSON only: {"kind": "..."}
kind is one of:
  person  a human being (someone, the speaker, a name, a family member)
  animal  a pet or other animal
  thing   an object
  place   a room or a spot in the home"""

DECIDE_SYSTEM = """You steer a small wheeled home robot called Beni that is exploring a home to reach a goal.
You are given the goal, what the robot's camera shows right now (levels read from the picture), the places it
already knows, what it did before, and a list of options. Pick the one option most likely to reach the goal.
Prefer unexplored openings that are wide and not blocked. Do not pick an option that just failed.
Reply with JSON only: {"choice": "<option key>", "why": "<at most 12 words>"}"""


class Brain:
    def __init__(self):
        self.model, self.tok = load(MODEL)

    def ask(self, system, user, max_tokens):
        prompt = self.tok.apply_chat_template(
            [{"role": "system", "content": system}, {"role": "user", "content": user}], add_generation_prompt=True, tokenize=False)
        with LOCK:
            t = time.time()
            text = generate(self.model, self.tok, prompt=prompt, max_tokens=max_tokens, verbose=False)
        m = re.search(r"\{.*\}", text, re.S)
        try:
            return json.loads(m.group(0)), text, round((time.time() - t) * 1000)
        except (AttributeError, ValueError):
            return None, text, round((time.time() - t) * 1000)


def handler(brain):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a): pass

        def send(self, code, obj):
            b = json.dumps(obj).encode()
            self.send_response(code); self.send_header("Content-Type", "application/json"); self.send_header("Content-Length", str(len(b))); self.end_headers()
            self.wfile.write(b)

        def do_GET(self):
            self.send(200, {"model": MODEL}) if self.path == "/health" else self.send_error(404)

        def do_POST(self):
            m = json.loads(self.rfile.read(int(self.headers.get("Content-Length") or 0)) or b"{}")
            if self.path == "/command":
                user = f"Places the robot already knows: {', '.join(m.get('places') or []) or 'none yet'}\nSentence: {m['text']}"
                out, text, ms = brain.ask(COMMAND_SYSTEM, user, 60)
                goal = str((out or {}).get("goal") or "").strip()
                if not out or out.get("intent") not in ("seek", "stand", "sit", "stop", "none") or (out["intent"] == "seek" and not goal):
                    return self.send(422, {"error": "unusable answer", "text": text, "ms": ms})
                if out["intent"] != "seek": return self.send(200, {"intent": out["intent"], "ms": ms})
                kind, text, ms2 = brain.ask(KIND_SYSTEM, f"Sentence: {m['text']}\nWhat it sends the robot to: {goal}", 20)
                if not kind or kind.get("kind") not in ("person", "animal", "thing", "place"):
                    return self.send(422, {"error": "unusable answer", "text": text, "ms": ms + ms2})
                return self.send(200, {"intent": "seek", "goal": goal, "person": kind["kind"] == "person", "ms": ms + ms2})
            if self.path == "/decide":
                keys = [o["key"] for o in m["options"]]
                user = json.dumps({"goal": m["goal"], "camera_shows": m.get("sees") or "no reading", "known_places": m.get("places") or [],
                                   "earlier": m.get("history") or [], "options": {o["key"]: o["text"] for o in m["options"]}}, indent=1)
                out, text, ms = brain.ask(DECIDE_SYSTEM, user, 60)
                if not out or out.get("choice") not in keys:
                    return self.send(422, {"error": "unusable answer", "text": text, "ms": ms})
                return self.send(200, {"choice": out["choice"], "why": str(out.get("why") or "")[:120], "ms": ms})
            self.send_error(404)

    return Handler


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8813)
    a = ap.parse_args()
    brain = Brain()
    print(f"brain on :{a.port}, model {MODEL}", flush=True)
    ThreadingHTTPServer(("127.0.0.1", a.port), handler(brain)).serve_forever()


if __name__ == "__main__":
    main()
