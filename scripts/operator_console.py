#!/usr/bin/env python3
"""Operator test console: single keys, no questionnaire, no schedule.

Runs next to pass_controller.py (trigger.mode manual, person_source none) and drives it over
its topics. Keys (no Enter needed):

  t      robot starts straight (new walk); while the robot is out on the shifted lane:
         start the return now
  l / r  pass on the LEFT / RIGHT: message + lateral shift now (while driving straight)
  b      beep (sync chime) on the speaker
  h      save the robot's current pose as HOME (start position, kept on the robot)
  x      drive back to HOME (reverses slowly; abort with a, space or the joystick)
  a, space  ABORT (stops the walk and the home drive)
  q      quit

Offset, shift duration, corridor width etc. are the pass controller's launch settings
(set:=...); the walks send no overrides.

Usage (inside the container):  robot_session.sh console
"""

import argparse
import json
import os
import select
import sys
import termios
import threading
import time
import tty

import rospy
from std_msgs.msg import Empty, String

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)


def parse_value(v):
    for f in (int, float):
        try:
            return f(v)
        except ValueError:
            pass
    return v


class Console(object):
    def __init__(self, a):
        self.a = a
        self.n = 0
        self.running_id = None
        self.state = None
        self.lock = threading.Lock()
        self.out_dir = os.path.join(REPO, "data", "OPERATOR",
                                    time.strftime("%Y%m%d_%H%M%S"))
        rospy.init_node("operator_console", anonymous=True, disable_signals=True)
        self.pub_req = rospy.Publisher("/hri/trial_request", String, queue_size=1)
        self.pub_trig = rospy.Publisher("/hri/manual_trigger", Empty, queue_size=5)
        self.pub_side = rospy.Publisher("/hri/manual_side", String, queue_size=5)
        self.pub_abort = rospy.Publisher("/hri/abort", String, queue_size=5)
        self.pub_home = rospy.Publisher("/hri/home", String, queue_size=5)
        self.pub_audio = rospy.Publisher("/hri/audio_request", String, queue_size=5)
        rospy.Subscriber("/hri/events", String, self.on_event, queue_size=50)
        rospy.Subscriber("/hri/state", String, self.on_state, queue_size=5)
        rospy.Subscriber("/hri/audio_status", String, self.on_audio, queue_size=5)

    # ------------------------------------------------------------------ ROS input
    def say(self, text):
        sys.stdout.write("\r" + text + "\r\n")
        sys.stdout.flush()

    def on_state(self, msg):
        try:
            self.state = json.loads(msg.data)
        except ValueError:
            pass

    def on_audio(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        self.say("  beep: %s %s" % ("played" if d.get("played") else "NOT played",
                                     d.get("detail") or ""))

    def on_event(self, msg):
        try:
            e = json.loads(msg.data)
        except ValueError:
            return
        ev = e.get("event")
        if ev == "trial_start":
            with self.lock:
                self.running_id = e.get("trial_id")
        elif ev == "trial_end":
            with self.lock:
                if self.running_id == e.get("trial_id"):
                    self.running_id = None
            self.say("  END: %s %s" % (e.get("outcome"), "; ".join(e.get("invalid_reasons") or [])))
        elif ev in ("abort", "safety_stop"):
            self.say("  %s: %s %s" % (ev.upper(), e.get("reason"), e.get("detail") or ""))
        elif ev in ("robot_start", "trigger", "shift_start", "pass_complete", "clear", "stop"):
            x = e.get("robot_x")
            self.say("  %s%s%s" % (ev, "" if x is None else " at x=%.2f" % x,
                                   " side " + e["side"] if e.get("side") else ""))
        elif ev == "home":
            self.say("  HOME: %s" % e.get("text"))

    # ------------------------------------------------------------------ actions
    def overrides(self):
        o = {}
        for kv in self.a.set or []:
            k, v = kv.split("=", 1)
            o[k.strip()] = parse_value(v.strip())
        return o

    def new_walk(self):
        self.n += 1
        t = (self.n - 1) % 99 + 1
        req = {"trial_id": "P999_B1_T%02d" % t, "participant": 999, "block": 1, "trial": t,
               "walk_index": t, "type": "robot", "message": "P", "side": "L",
               "stimulus_id": "P_L", "code": "0", "out_dir": self.out_dir, "repeat_of": None,
               "overrides": self.overrides()}
        if not os.path.isdir(self.out_dir):
            os.makedirs(self.out_dir)
        self.pub_req.publish(String(data=json.dumps(req)))
        self.say("walk %d: starting straight" % self.n)
        t_end = time.time() + 3.0
        while time.time() < t_end:
            with self.lock:
                if self.running_id == req["trial_id"]:
                    break
            time.sleep(0.05)
        else:
            self.say("  the controller did not start the walk (see its tab for the reason)")
            return
        time.sleep(0.1)
        self.pub_trig.publish(Empty())

    def key(self, c):
        with self.lock:
            running = self.running_id is not None
        st = (self.state or {}).get("state")
        if c == "t":
            if not running:
                self.new_walk()
            elif st in ("PASS",):
                self.pub_trig.publish(Empty())
                self.say("  return now")
            else:
                self.say("  (walk running, state %s: use l / r for the pass, a to abort)" % st)
        elif c in ("l", "r"):
            if running:
                self.pub_side.publish(String(data=c.upper()))
            else:
                self.say("  no walk running: press t first")
        elif c == "b":
            self.pub_audio.publish(String(data=json.dumps(
                {"id": "op_beep_%d" % int(time.time() * 1000), "kind": "sync_chime"})))
        elif c == "h":
            self.pub_home.publish(String(data="set"))
        elif c == "x":
            if running:
                self.say("  walk running: abort first (a)")
            else:
                self.pub_home.publish(String(data="go"))
        elif c in ("a", " "):
            self.pub_abort.publish(String(data="operator"))
            self.pub_home.publish(String(data="stop"))
            self.say("  ABORT sent")

    def run(self):
        self.say(__doc__.split("Usage")[0].strip().replace("\n", "\r\n"))
        t_end = time.time() + 5.0
        while self.pub_req.get_num_connections() == 0 and time.time() < t_end:
            time.sleep(0.1)
        if self.pub_req.get_num_connections() == 0:
            self.say("WARNING: no pass controller on /hri/trial_request yet")
        else:
            self.say("pass controller connected.")
        fd = sys.stdin.fileno()
        old = termios.tcgetattr(fd)
        try:
            tty.setcbreak(fd)
            while not rospy.is_shutdown():
                r, _, _ = select.select([sys.stdin], [], [], 0.2)
                if not r:
                    continue
                c = sys.stdin.read(1).lower()
                if c == "q":
                    with self.lock:
                        running = self.running_id is not None
                    if running:
                        self.pub_abort.publish(String(data="operator"))
                    self.pub_home.publish(String(data="stop"))
                    break
                self.key(c)
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old)
            rospy.signal_shutdown("quit")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--set", action="append", help="extra trial override KEY=VALUE")
    a = ap.parse_args(rospy.myargv()[1:])
    Console(a).run()


if __name__ == "__main__":
    main()
