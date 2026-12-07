#!/usr/bin/env python3
"""Measure the real robot's top speed, acceleration and stopping distance (safely).

Drives the robot straight ahead along a short, free stretch: ramps the /cmd_vel speed up at
``--acc`` to ``--speed``, holds it, and brakes so that the commanded travel ends at
``--distance`` (odometry). Logs /odom and the commanded speed to a CSV and prints the achieved
cruise speed, the measured acceleration and the stopping distance. Use the result to set
``robot.v_robot``, ``robot.acc_v`` and ``robot.dec_v`` in config/experiment.yaml.

Safety:
  * asks for confirmation (type YES) before moving; E3 holds the hardware e-stop;
  * any joystick button (/joy), Ctrl+C, SIGTERM or SIGHUP -> zero command at once, wait until
    the robot is at rest (max 2 s), then a 0.5 s stream of zeros, then exit. The node runs with
    ``disable_signals=True`` so that rospy does not close the /cmd_vel publisher before the zeros
    are sent; a second Ctrl+C skips the wait but still sends the zero stream. Any other ROS
    shutdown (rosnode kill, master gone) sends the zero stream from a ``rospy.on_shutdown`` hook,
    which runs before rospy closes the topics;
  * stops if /odom is older than 0.5 s, if the robot travels 1 m beyond the requested distance,
    or after a timeout;
  * refuses distance > 3.0 m, speed > robot.v_robot_limit or acc/dec > 1.0 m/s^2 unless
    ``--i-understand`` is given (never more than 5.0 m, 1.5 m/s, 2.0 m/s^2);
  * warns / refuses when another node (move_base) also publishes /cmd_vel.
Only roscore + motor (robot_launch start.launch) must run; the pass controller must NOT run.

Usage (inside the robot container, scripts/robot_session.sh speed ... does the sourcing)::

    measure_robot_speed.py --speed 0.5 --distance 2.0                 # first, gentle test
    measure_robot_speed.py --speed 0.8 --distance 3.0                 # at the current cap
    measure_robot_speed.py --speed 1.0 --distance 3.0 --i-understand  # above the cap: shows the
                                                                      # real saturation speed
    measure_robot_speed.py --speed 0.8 --distance 3.0 --stop step     # zero command at the end:
                                                                      # the robot's own braking
    measure_robot_speed.py --speed 0.6 --distance 2.0 --dry-run       # print the plan, no ROS

The real drive chain (docs/INTERFACES.md section 5) caps the wheel speed at max_motor_rpm 1900
(~0.80 m/s); commanding more than that only shows the cap. Raising it is the team's decision.
"""
from __future__ import print_function

import argparse
import csv
import math
import os
import signal
import sys
import threading
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))

from hearing_pass.config import load_config  # noqa: E402
from hearing_pass.profiles import LongitudinalProfile  # noqa: E402

SAFE_MAX_DISTANCE = 3.0      # m, without --i-understand
SAFE_MAX_ACC = 1.0           # m/s^2, without --i-understand (acc and dec)
HARD_MAX_DISTANCE = 5.0      # m, never exceeded
HARD_MAX_SPEED = 1.5         # m/s, never exceeded (protocol's top speed)
HARD_MAX_ACC = 2.0           # m/s^2, never exceeded
OVERSHOOT_ABORT = 1.0        # m beyond --distance -> abort
ODOM_TIMEOUT = 0.5           # s
STOPPED_V = 0.02             # m/s: "at rest"
STOPPED_HOLD = 0.3           # s at rest -> stopped
ZERO_STREAM_S = 0.5          # s of zero commands at the end / on any stop
ZERO_STREAM_PERIOD = 0.05    # s between zero commands
ABORT_WAIT_S = 2.0           # s max wait for rest after an abort before the zero stream

CSV_COLUMNS = ["t_ros", "t_rel", "phase", "cmd_v", "odom_v", "odom_w", "odom_x", "odom_y",
               "odom_yaw", "travelled", "v_pos"]


# --------------------------------------------------------------------------- ROS-free logic

def check_limits(speed, distance, acc, dec, v_limit, i_understand=False):
    """List of reasons to refuse the run (empty = OK)."""
    errs = []
    if not (speed > 0):
        errs.append("--speed must be > 0")
    if not (distance > 0):
        errs.append("--distance must be > 0")
    if not (acc > 0) or not (dec > 0):
        errs.append("--acc and --dec must be > 0")
    if errs:
        return errs
    if speed > HARD_MAX_SPEED:
        errs.append("speed %.2f > hard maximum %.2f m/s" % (speed, HARD_MAX_SPEED))
    if distance > HARD_MAX_DISTANCE:
        errs.append("distance %.2f > hard maximum %.2f m" % (distance, HARD_MAX_DISTANCE))
    if max(acc, dec) > HARD_MAX_ACC:
        errs.append("acc/dec %.2f > hard maximum %.2f m/s^2" % (max(acc, dec), HARD_MAX_ACC))
    if not i_understand:
        if speed > v_limit + 1e-9:
            errs.append("speed %.2f > robot.v_robot_limit %.2f m/s (add --i-understand)"
                        % (speed, v_limit))
        if distance > SAFE_MAX_DISTANCE + 1e-9:
            errs.append("distance %.2f > %.1f m (add --i-understand)"
                        % (distance, SAFE_MAX_DISTANCE))
        if max(acc, dec) > SAFE_MAX_ACC + 1e-9:
            errs.append("acc/dec %.2f > %.1f m/s^2 (add --i-understand)"
                        % (max(acc, dec), SAFE_MAX_ACC))
    return errs


class SpeedTest(object):
    """Command generator: ramp up at ``acc`` to ``speed``; brake at ``dec`` so the robot stops
    at ``distance`` (stop-distance cap of LongitudinalProfile, on the odometry travel); with
    ``stop='step'`` hold the speed until ``distance`` and then command 0 at once."""

    def __init__(self, speed, distance, acc, dec, stop="ramp"):
        self.prof = LongitudinalProfile(speed, acc, dec)
        self.speed, self.distance, self.stop = float(speed), float(distance), stop
        self.v_cmd = 0.0
        self.phase = "accel"

    def command(self, travelled, dt):
        if self.phase == "done":
            return 0.0, self.phase
        if self.stop == "step":
            if travelled >= self.distance:
                self.v_cmd, self.phase = 0.0, "brake"
            else:
                self.v_cmd = self.prof.step(self.v_cmd, self.speed, dt)
                self.phase = "cruise" if self.v_cmd >= self.speed - 1e-9 else "accel"
            return self.v_cmd, self.phase
        v = self.prof.command(self.v_cmd, dt, x_now=travelled, stop_x=self.distance,
                              v_target=self.speed)
        if v < self.v_cmd - 1e-12 or (self.phase == "brake" and v <= self.v_cmd):
            self.phase = "brake"
        elif v >= self.speed - 1e-9:
            self.phase = "cruise"
        elif self.phase != "brake":
            self.phase = "accel"
        self.v_cmd = v
        return v, self.phase


def plan_profile(speed, distance, acc, dec, rate=20.0, stop="ramp", t_max=60.0):
    """Commanded profile for an ideal robot that follows the command exactly (``--dry-run``,
    tests). Rows: dicts with t_rel, phase, cmd_v, x."""
    st = SpeedTest(speed, distance, acc, dec, stop)
    dt = 1.0 / rate
    x, t, rows = 0.0, 0.0, []
    while t < t_max:
        v, phase = st.command(x, dt)
        rows.append({"t_rel": t, "phase": phase, "cmd_v": v, "x": x})
        x += v * dt
        t += dt
        if phase == "brake" and v <= 0.0:
            rows.append({"t_rel": t, "phase": "done", "cmd_v": 0.0, "x": x})
            break
    return rows


def _linfit_slope(ts, vs):
    n = len(ts)
    if n < 2:
        return None
    mt, mv = sum(ts) / n, sum(vs) / n
    den = sum((t - mt) ** 2 for t in ts)
    if den <= 0:
        return None
    return sum((t - mt) * (v - mv) for t, v in zip(ts, vs)) / den


def analyse(rows, target):
    """Summary of a run. ``rows``: dicts with t_rel, phase, cmd_v, odom_v, travelled.

    - ``v_peak``: highest odometry speed;
    - ``v_cruise_mean`` / ``v_cruise_sd``: odometry speed over the second half of the cruise
      phase (commanded speed = target), None without a cruise phase;
    - ``acc_measured``: slope of a line fit to odom speed vs time between 10 % and 90 % of the
      peak, before the peak;
    - ``t_10_90``: time from 10 % to 90 % of the peak;
    - ``stop_distance`` / ``stop_time``: travel / time from the first braking command until the
      robot is at rest (|v| < 0.02 m/s for 0.3 s; else until the last row);
    - ``travelled``: total odometry travel; ``reached_target``: v_peak >= 95 % of the target.
    """
    out = {"target": float(target), "n_rows": len(rows)}
    if not rows:
        return out
    vs = [float(r["odom_v"]) for r in rows]
    ts = [float(r["t_rel"]) for r in rows]
    i_peak = max(range(len(vs)), key=lambda i: vs[i])
    v_peak = vs[i_peak]
    out["v_peak"] = v_peak
    out["travelled"] = float(rows[-1]["travelled"])
    cruise = [i for i, r in enumerate(rows) if r["phase"] == "cruise"]
    if cruise:
        half = cruise[len(cruise) // 2:]
        cv = [vs[i] for i in half]
        m = sum(cv) / len(cv)
        out["v_cruise_mean"] = m
        out["v_cruise_sd"] = math.sqrt(sum((v - m) ** 2 for v in cv) / len(cv))
        out["cruise_s"] = ts[cruise[-1]] - ts[cruise[0]]
    else:
        out["v_cruise_mean"] = None
        out["v_cruise_sd"] = None
        out["cruise_s"] = 0.0
    sel = [i for i in range(i_peak + 1) if 0.1 * v_peak <= vs[i] <= 0.9 * v_peak]
    out["acc_measured"] = _linfit_slope([ts[i] for i in sel], [vs[i] for i in sel]) \
        if len(sel) >= 3 else None
    out["t_10_90"] = (ts[sel[-1]] - ts[sel[0]]) if len(sel) >= 2 else None
    brake = [i for i, r in enumerate(rows) if r["phase"] in ("brake", "done", "abort")]
    out["stop_distance"] = None
    out["stop_time"] = None
    if brake:
        i0 = brake[0]
        i_rest = len(rows) - 1
        for i in range(i0, len(rows)):
            window = [vs[k] for k in range(i, len(rows)) if ts[k] - ts[i] <= STOPPED_HOLD]
            if all(abs(v) < STOPPED_V for v in window):
                i_rest = i
                break
        out["stop_distance"] = float(rows[i_rest]["travelled"]) - float(rows[i0]["travelled"])
        out["stop_time"] = ts[i_rest] - ts[i0]
        out["v_at_brake"] = vs[i0]
    out["reached_target"] = bool(v_peak >= 0.95 * float(target))
    return out


def format_summary(a):
    def f(v, fmt="%.3f"):
        return "-" if v is None else fmt % v
    lines = [
        "target speed        %s m/s" % f(a.get("target")),
        "peak odom speed     %s m/s  (reached target: %s)" % (f(a.get("v_peak")),
                                                             a.get("reached_target")),
        "cruise speed        %s m/s  (sd %s, over the 2nd half of %s s cruise)" % (
            f(a.get("v_cruise_mean")), f(a.get("v_cruise_sd")), f(a.get("cruise_s"), "%.2f")),
        "acceleration        %s m/s^2 (10-90 %% of peak in %s s)" % (
            f(a.get("acc_measured")), f(a.get("t_10_90"), "%.2f")),
        "stopping distance   %s m in %s s (from first braking command, v then %s m/s)" % (
            f(a.get("stop_distance")), f(a.get("stop_time"), "%.2f"), f(a.get("v_at_brake"))),
        "total travel        %s m" % f(a.get("travelled")),
    ]
    return "\n".join(lines)


class ZeroStreamer(object):
    """Thread-safe /cmd_vel gate (ROS-free; ``publish(v)`` sends one speed command).

    ``command(v)`` publishes ``v``, or 0 once ``stream()`` has started (so a shutdown hook running
    in another thread can never be followed by a stale cruise command). ``stream()`` publishes
    zeros for ``duration`` s every ``period`` s and returns the count; ``armed`` is True while a
    non-zero command has been sent since the last zero stream. ``on_shutdown`` is meant for
    ``rospy.on_shutdown``: rospy runs those hooks *before* it closes the publishers.
    """

    def __init__(self, publish, duration=ZERO_STREAM_S, period=ZERO_STREAM_PERIOD,
                 sleep=time.sleep, clock=time.time):
        self._publish = publish
        self.duration, self.period = float(duration), float(period)
        self._sleep, self._clock = sleep, clock
        self._lock = threading.Lock()
        self.stopping = False
        self.armed = False
        self.n_streams = 0

    def command(self, v):
        with self._lock:
            v = 0.0 if self.stopping else float(v)
            self._publish(v)
            if v != 0.0:
                self.armed = True
            return v

    def stream(self):
        with self._lock:
            self.stopping = True
        n = 0
        t_end = self._clock() + self.duration
        while True:
            with self._lock:
                self._publish(0.0)
            n += 1
            if self._clock() >= t_end:
                break
            self._sleep(self.period)
        with self._lock:
            self.armed = False
            self.n_streams += 1
        return n

    def on_shutdown(self):
        if self.armed:
            self.stream()


class SignalGuard(object):
    """Context manager: SIGINT / SIGTERM / SIGHUP do not kill the drive loop but call
    ``on_signal(reason)`` (the loop then brakes to zero). A second SIGINT raises
    KeyboardInterrupt (the caller still sends the zero stream in ``finally``). While ``busy()``
    is True (zero stream running) signals are ignored. Must be used in the main thread; the
    previous handlers are restored on exit."""

    NAMES = (("SIGINT", "Ctrl+C"), ("SIGTERM", "SIGTERM"), ("SIGHUP", "SIGHUP"))

    def __init__(self, on_signal, busy=lambda: False):
        self.on_signal, self.busy = on_signal, busy
        self.count = 0
        self._old = {}

    def _handler(self, signum, _frame):
        if self.busy():
            return
        self.count += 1
        reason = dict((getattr(signal, n), r) for n, r in self.NAMES
                      if hasattr(signal, n)).get(signum, "signal %d" % signum)
        if self.count > 1 and signum == signal.SIGINT:
            raise KeyboardInterrupt
        self.on_signal(reason)

    def __enter__(self):
        for name, _ in self.NAMES:
            sig = getattr(signal, name, None)
            if sig is not None:
                self._old[sig] = signal.signal(sig, self._handler)
        return self

    def __exit__(self, *exc):
        for sig, old in self._old.items():
            signal.signal(sig, old)
        self._old = {}
        return False


# --------------------------------------------------------------------------- ROS part

def _yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def _cmd_vel_publishers(topic):
    try:
        import rosgraph
        state = rosgraph.Master("/measure_robot_speed").getSystemState()
        for t, nodes in state[0]:
            if t == topic:
                return list(nodes)
    except Exception:   # noqa: BLE001 - diagnostics only
        return None
    return []


def run_ros(a, cfg):
    import rospy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Joy

    # disable_signals=True: with rospy's own SIGINT handler, Ctrl+C shuts rospy down and closes
    # every publisher before our code can send the zero stream (publish() on a closed topic is
    # a silent no-op). SignalGuard handles the signals instead.
    rospy.init_node("measure_robot_speed", disable_signals=True)
    try:
        return _drive(a, cfg, rospy, Twist, Odometry, Joy)
    except KeyboardInterrupt:
        print("\nInterrupted (Ctrl+C).")
        return 1
    finally:
        rospy.signal_shutdown("measure_robot_speed finished")


def _drive(a, cfg, rospy, Twist, Odometry, Joy):
    odom_topic = a.odom_topic or cfg.get_path("robot_pose.odom_topic")
    joy_topic = cfg.get_path("safety.joystick_topic")
    st = {"odom": None, "t_odom": None, "abort": None}

    def on_odom(m):
        p = m.pose.pose
        st["odom"] = (p.position.x, p.position.y, _yaw(p.orientation),
                      m.twist.twist.linear.x, m.twist.twist.angular.z)
        st["t_odom"] = time.time()

    def on_joy(m):
        if any(b for b in m.buttons):
            st["abort"] = "joystick button"

    pub = rospy.Publisher(a.cmd_topic, Twist, queue_size=1)

    def publish_v(v):
        tw = Twist()
        tw.linear.x = v
        pub.publish(tw)

    streamer = ZeroStreamer(publish_v)
    # any other shutdown path (rosnode kill, master shutdown): the hook runs before rospy
    # closes the publisher, so the zeros still go out
    rospy.on_shutdown(streamer.on_shutdown)
    rospy.Subscriber(odom_topic, Odometry, on_odom, queue_size=50)
    rospy.Subscriber(joy_topic, Joy, on_joy, queue_size=10)

    t_wait = time.time()
    while st["odom"] is None and time.time() - t_wait < 3.0 and not rospy.is_shutdown():
        time.sleep(0.05)
    if st["odom"] is None:
        print("ERROR: no %s within 3 s. Is the motor stack (robot_launch start.launch) running?"
              % odom_topic)
        return 2
    time.sleep(0.5)
    pubs = _cmd_vel_publishers(a.cmd_topic)
    others = [n for n in (pubs or []) if n != rospy.get_name()]
    if others:
        print("Other /cmd_vel publishers: %s" % ", ".join(others))
        bad = [n for n in others if "joy" not in n.lower()]
        if bad and not a.i_understand:
            print("ERROR: %s also publish %s (move_base / pass_controller?). Stop them first "
                  "(~/mrun.sh stop on the Orin, then start only roscore + motor)."
                  % (", ".join(bad), a.cmd_topic))
            return 2
    if abs(st["odom"][3]) > 0.05:
        print("ERROR: the robot is moving (odom v = %.2f m/s)." % st["odom"][3])
        return 2

    print("\nPlan: straight ahead %.2f m, speed %.2f m/s, acc %.2f, dec %.2f m/s^2, stop=%s"
          % (a.distance, a.speed, a.acc, a.dec, a.stop))
    print("Keep at least %.1f m free ahead of the robot; E3 holds the hardware e-stop."
          % (a.distance + 2.0))
    print("Any joystick button or Ctrl+C stops the robot.")
    try:
        ans = input("Type YES to drive: ")
    except EOFError:
        ans = ""
    if ans.strip() != "YES":
        print("Not confirmed; nothing was sent.")
        return 1
    st["abort"] = None

    log = a.log or os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "logs",
                                "speed_%s_v%.2f_d%.1f.csv" % (time.strftime("%Y%m%d_%H%M%S"),
                                                             a.speed, a.distance))
    log = os.path.abspath(log)
    if not os.path.isdir(os.path.dirname(log)):
        os.makedirs(os.path.dirname(log))
    test = SpeedTest(a.speed, a.distance, a.acc, a.dec, a.stop)
    dt = 1.0 / a.rate
    x0, y0, yaw0 = st["odom"][0], st["odom"][1], st["odom"][2]
    t_ros0 = rospy.get_time()
    t0 = time.time()
    t_limit = a.distance / a.speed * 3.0 + a.speed / a.acc + a.speed / a.dec + 5.0
    rows = []
    prev = None
    rest_since = None
    t_abort = None
    reason = "done"
    finished = False
    rate = rospy.Rate(a.rate)

    def on_signal(why):
        if not st["abort"]:
            st["abort"] = why

    with open(log, "w") as fh, SignalGuard(on_signal, busy=lambda: streamer.stopping):
        w = csv.writer(fh, lineterminator="\n")
        w.writerow(CSV_COLUMNS)
        try:
            while True:
                if rospy.is_shutdown():
                    if reason == "done":
                        reason = "ROS shutdown"
                    break
                now = time.time()
                od = st["odom"]
                dx, dy = od[0] - x0, od[1] - y0
                travelled = dx * math.cos(yaw0) + dy * math.sin(yaw0)
                v_pos = None
                if prev is not None and now > prev[0]:
                    v_pos = (travelled - prev[1]) / (now - prev[0])
                prev = (now, travelled)
                if reason == "done":
                    if st["abort"]:
                        reason = st["abort"]
                    elif now - st["t_odom"] > ODOM_TIMEOUT:
                        reason = "odom stale"
                    elif travelled > a.distance + OVERSHOOT_ABORT:
                        reason = "overshoot"
                    elif now - t0 > t_limit:
                        reason = "timeout"
                if reason != "done":
                    v, phase = 0.0, "abort"
                    t_abort = t_abort or now
                else:
                    v, phase = test.command(travelled, dt)
                v = streamer.command(v)
                row = {"t_ros": rospy.get_time(), "t_rel": rospy.get_time() - t_ros0,
                       "phase": phase, "cmd_v": v, "odom_v": od[3], "odom_w": od[4],
                       "odom_x": od[0], "odom_y": od[1], "odom_yaw": od[2],
                       "travelled": travelled, "v_pos": v_pos}
                rows.append(row)
                w.writerow(["" if row[c] is None else
                            ("%.6f" % row[c] if isinstance(row[c], float) else row[c])
                            for c in CSV_COLUMNS])
                if phase in ("brake", "abort") and v == 0.0:
                    if abs(od[3]) < STOPPED_V:
                        rest_since = rest_since or now
                        if now - rest_since >= STOPPED_HOLD:
                            finished = True
                            break
                    else:
                        rest_since = None
                    if phase == "abort" and now - t_abort > ABORT_WAIT_S:
                        break
                rate.sleep()
        except KeyboardInterrupt:
            reason = "Ctrl+C (twice)"
        except rospy.ROSInterruptException:
            if reason == "done":
                reason = "ROS shutdown"
        finally:
            # publisher still open: rospy has not been shut down by a signal (disable_signals)
            streamer.stream()
    if reason == "done" and not finished:
        reason = "stopped early"
    if reason != "done":
        print("\nABORTED: %s (zero speed sent)." % reason)
    a_sum = analyse(rows, a.speed)
    print("\n" + format_summary(a_sum))
    print("log: %s" % log)
    return 0 if reason == "done" else 3


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--speed", type=float, required=True, help="commanded cruise speed, m/s")
    ap.add_argument("--distance", type=float, required=True,
                    help="commanded travel (odometry), m (<= %.1f)" % SAFE_MAX_DISTANCE)
    ap.add_argument("--acc", type=float, default=None, help="ramp-up, m/s^2 (default robot.acc_v)")
    ap.add_argument("--dec", type=float, default=None, help="braking, m/s^2 (default robot.dec_v)")
    ap.add_argument("--stop", choices=("ramp", "step"), default="ramp",
                    help="ramp: brake at --dec to stop at --distance; step: command 0 at "
                         "--distance (measures the robot's own braking; it overshoots)")
    ap.add_argument("--rate", type=float, default=None, help="Hz (default robot.control_rate)")
    ap.add_argument("--config", default=None, help="config file (default config/experiment.yaml)")
    ap.add_argument("--cmd-topic", default="/cmd_vel")
    ap.add_argument("--odom-topic", default=None, help="default robot_pose.odom_topic")
    ap.add_argument("--log", default=None, help="CSV path (default logs/speed_<time>.csv)")
    ap.add_argument("--i-understand", action="store_true",
                    help="allow speed > robot.v_robot_limit, distance > 3 m, acc/dec > 1 m/s^2")
    ap.add_argument("--dry-run", action="store_true", help="print the commanded plan; no ROS")
    a = ap.parse_args(argv)
    cfg = load_config(a.config)
    a.acc = cfg.get_path("robot.acc_v") if a.acc is None else a.acc
    a.dec = cfg.get_path("robot.dec_v") if a.dec is None else a.dec
    a.rate = cfg.get_path("robot.control_rate") if a.rate is None else a.rate
    errs = check_limits(a.speed, a.distance, a.acc, a.dec, cfg.get_path("robot.v_robot_limit"),
                        a.i_understand)
    if errs:
        for e in errs:
            print("REFUSED: " + e)
        return 2
    if a.dry_run:
        rows = plan_profile(a.speed, a.distance, a.acc, a.dec, a.rate, a.stop)
        step = max(1, int(round(a.rate / 4)))
        print("t_rel  phase   cmd_v  x  (ideal robot)")
        shown = rows[::step]
        if shown[-1] is not rows[-1]:
            shown.append(rows[-1])
        for r in shown:
            print("%5.2f  %-6s  %.3f  %.3f" % (r["t_rel"], r["phase"], r["cmd_v"], r["x"]))
        return 0
    return run_ros(a, cfg)


if __name__ == "__main__":
    sys.exit(main())
