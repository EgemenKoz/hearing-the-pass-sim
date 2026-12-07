"""Stop paths of scripts/measure_robot_speed.py with a fake ``rospy`` (no ROS needed).

The fake mimics the rospy behaviour that matters here:

- ``init_node(disable_signals=False)`` installs a SIGINT handler that calls ``signal_shutdown``
  (as rospy does);
- ``signal_shutdown`` runs the ``on_shutdown`` hooks first, then closes every publisher;
  ``publish`` on a closed topic is a silent no-op;
- ``Rate.sleep`` raises ``ROSInterruptException`` after shutdown.

The robot is a fake that follows the commanded speed exactly. Test fixtures only, not data.
"""
import importlib.util
import os
import signal
import sys
import threading
import time
import types

import pytest

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))


def _module():
    path = os.path.join(REPO, "scripts", "measure_robot_speed.py")
    spec = importlib.util.spec_from_file_location("measure_robot_speed_t", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _ns(**kw):
    return types.SimpleNamespace(**kw)


class FakeROS(object):
    def __init__(self, event, event_at=20):
        self.event, self.event_at = event, event_at
        self.open_values = []          # commands that really went out (publisher open)
        self.closed = False
        self.shutdown = False
        self.hooks = []
        self.init_kwargs = None
        self.cb = {}
        self.x, self.v = 0.0, 0.0
        self.n_sleep = 0
        self.event_index = None        # len(open_values) when the event happened
        self.old_sigint = signal.getsignal(signal.SIGINT)

    # ------------------------------------------------------------------ fake modules
    def modules(self):
        fake = self

        class ROSInterruptException(Exception):
            pass

        class Publisher(object):
            def __init__(self, topic, cls, queue_size=None):
                pass

            def publish(self, msg):
                if fake.closed:
                    return                         # rospy: silent no-op on a closed topic
                fake.open_values.append(float(msg.linear.x))
                fake.v = float(msg.linear.x)       # ideal robot

        def Subscriber(topic, cls, cb, queue_size=None, **kw):
            fake.cb[cls.__name__] = cb
            if cls.__name__ == "Odometry":
                fake.start_odom()

        class Rate(object):
            def __init__(self, hz):
                self.dt = 1.0 / float(hz)

            def sleep(self):
                if fake.shutdown:
                    raise ROSInterruptException()
                time.sleep(0.005)
                fake.n_sleep += 1
                fake.x += fake.v * self.dt
                fake.feed_odom()
                if fake.n_sleep == fake.event_at:
                    fake.fire()

        def init_node(name, **kw):
            fake.init_kwargs = kw
            if not kw.get("disable_signals", False):
                signal.signal(signal.SIGINT, lambda s, f: fake.signal_shutdown("signal-2"))

        rospy = types.ModuleType("rospy")
        rospy.ROSInterruptException = ROSInterruptException
        rospy.Publisher, rospy.Subscriber, rospy.Rate = Publisher, Subscriber, Rate
        rospy.init_node = init_node
        rospy.on_shutdown = self.hooks.append
        rospy.signal_shutdown = self.signal_shutdown
        rospy.is_shutdown = lambda: fake.shutdown
        rospy.get_time = time.time
        rospy.get_name = lambda: "/measure_robot_speed"
        self.ROSInterruptException = ROSInterruptException

        class Twist(object):
            def __init__(self):
                self.linear = _ns(x=0.0, y=0.0, z=0.0)
                self.angular = _ns(x=0.0, y=0.0, z=0.0)

        class Odometry(object):
            pass

        class Joy(object):
            pass

        mods = {"rospy": rospy, "rosgraph": None}
        for pkg, names in (("geometry_msgs", {"Twist": Twist}),
                           ("nav_msgs", {"Odometry": Odometry}),
                           ("sensor_msgs", {"Joy": Joy})):
            top = types.ModuleType(pkg)
            msg = types.ModuleType(pkg + ".msg")
            for k, v in names.items():
                setattr(msg, k, v)
            top.msg = msg
            mods[pkg], mods[pkg + ".msg"] = top, msg
        return mods

    # ------------------------------------------------------------------ behaviour
    def start_odom(self):
        """/odom at ~50 Hz from a background thread, as on the robot."""
        self.stop_odom = threading.Event()

        def loop():
            while not self.stop_odom.is_set():
                self.feed_odom()
                time.sleep(0.02)

        th = threading.Thread(target=loop)
        th.daemon = True
        th.start()

    def feed_odom(self):
        m = _ns(pose=_ns(pose=_ns(position=_ns(x=self.x, y=0.0, z=0.0),
                                  orientation=_ns(x=0.0, y=0.0, z=0.0, w=1.0))),
                twist=_ns(twist=_ns(linear=_ns(x=self.v), angular=_ns(z=0.0))))
        self.cb["Odometry"](m)

    def signal_shutdown(self, reason):
        if self.shutdown:
            return
        for h in list(self.hooks):        # rospy: client hooks run before the topics close
            h()
        self.shutdown = True
        self.closed = True

    def fire(self):
        self.event_index = len(self.open_values)
        if self.event == "sigint":
            signal.raise_signal(signal.SIGINT)
        elif self.event == "sigint_twice":
            signal.raise_signal(signal.SIGINT)
            signal.raise_signal(signal.SIGINT)
        elif self.event == "kill":                     # rosnode kill / master shutdown
            self.signal_shutdown("kill")
            raise self.ROSInterruptException()
        elif self.event == "joy":
            self.cb["Joy"](_ns(buttons=[0, 0, 0, 0, 1]))


@pytest.fixture
def run_speed(monkeypatch, tmp_path):
    fakes = []

    def run(event, event_at=20):
        fake = FakeROS(event, event_at)
        fakes.append(fake)
        for k, v in fake.modules().items():
            monkeypatch.setitem(sys.modules, k, v)
        monkeypatch.setattr("builtins.input", lambda prompt="": "YES")
        mod = _module()
        rc = mod.main(["--speed", "0.5", "--distance", "2.0", "--log",
                       str(tmp_path / ("speed_%s.csv" % event))])
        return fake, mod, rc

    yield run
    for f in fakes:
        signal.signal(signal.SIGINT, f.old_sigint)
        if hasattr(f, "stop_odom"):
            f.stop_odom.set()


def _check_zero_tail(fake, mod):
    assert fake.event_index is not None
    assert any(v > 0.1 for v in fake.open_values[:fake.event_index]), "robot never moved"
    tail = fake.open_values[fake.event_index:]
    n_min = int(mod.ZERO_STREAM_S / mod.ZERO_STREAM_PERIOD) - 1
    assert len(tail) >= n_min, tail
    assert all(v == 0.0 for v in tail), "a non-zero command went out after the stop"
    assert fake.open_values[-1] == 0.0


@pytest.mark.parametrize("event", ["sigint", "sigint_twice", "joy"])
def test_stop_sends_zero_stream_before_rospy_closes(run_speed, event):
    before = signal.getsignal(signal.SIGINT)
    fake, mod, rc = run_speed(event)
    assert fake.init_kwargs.get("disable_signals") is True
    assert rc == 3
    _check_zero_tail(fake, mod)
    assert fake.shutdown and fake.closed              # rospy shut down only at the very end
    assert signal.getsignal(signal.SIGINT) is before  # handlers restored


def test_external_shutdown_sends_zeros_from_hook(run_speed):
    fake, mod, rc = run_speed("kill")
    assert rc == 3
    _check_zero_tail(fake, mod)


def test_normal_run_ends_with_zeros(run_speed):
    fake, mod, rc = run_speed("none", event_at=10 ** 9)
    assert rc == 0
    assert max(fake.open_values) == pytest.approx(0.5)
    assert fake.open_values[-1] == 0.0
    assert fake.x == pytest.approx(2.0, abs=0.1)


def test_zero_streamer_gate():
    mod = _module()
    sent = []
    clock = [0.0]

    def sleep(dt):
        clock[0] += dt

    zs = mod.ZeroStreamer(sent.append, duration=0.5, period=0.05, sleep=sleep,
                          clock=lambda: clock[0])
    assert zs.command(0.7) == 0.7 and zs.armed
    zs.on_shutdown()                                  # armed -> streams
    assert sent[-1] == 0.0 and len(sent) >= 10 and not zs.armed
    n = len(sent)
    zs.on_shutdown()                                  # not armed: nothing more
    assert len(sent) == n
    assert zs.command(0.7) == 0.0                     # after a stop: only zeros go out
    assert sent[-1] == 0.0
