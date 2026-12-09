"""Remote audio (audio.mode: remote): robot-side RemoteAudioServer + AudioPlayer against the real
laptop player (tools/laptop_audio_player.py) over a localhost TCP socket; the sound backend is
a fake that records what it was asked to play."""
import importlib.util
import os
import shutil
import socket
import struct
import threading
import time
import types
import wave

import pytest

from hearing_pass.audio import AudioError, AudioPlayer
from hearing_pass.audio_remote import RemoteAudioServer

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
_spec = importlib.util.spec_from_file_location(
    "laptop_audio_player", os.path.join(ROOT, "tools", "laptop_audio_player.py"))
lap = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(lap)


def write_wav(path, seconds, value=1000, rate=8000):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    w = wave.open(path, "wb")
    w.setnchannels(1)
    w.setsampwidth(2)
    w.setframerate(rate)
    w.writeframes(struct.pack("<h", value) * int(rate * seconds))
    w.close()


class FakeBackend(object):
    def __init__(self):
        self.played, self.stops = [], 0

    def name(self):
        return "fake"

    def play(self, path):
        self.played.append(path)

    def stop(self):
        self.stops += 1


def free_port():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


def wait_for(cond, timeout=3.0):
    t_end = time.time() + timeout
    while time.time() < t_end:
        if cond():
            return True
        time.sleep(0.01)
    return False


@pytest.fixture
def setup(tmp_path):
    robot = tmp_path / "robot"
    for name, sec in (("chime.wav", 0.2), ("I_R.wav", 0.5), ("sync.wav", 0.3)):
        write_wav(str(robot / "stimuli" / name), sec)
    laptop = tmp_path / "laptop"
    shutil.copytree(str(robot), str(laptop))
    entry = {"id": "I_R", "chime_file": str(robot / "stimuli" / "chime.wav"),
             "file": str(robot / "stimuli" / "I_R.wav"), "chime_to_message_s": 0.4,
             "word_end_s": 0.3, "duration_s": 0.5}
    manifest = types.SimpleNamespace(stimuli={"I_R": entry},
                                     sync_chime_file=str(robot / "stimuli" / "sync.wav"))
    port = free_port()
    logs = []
    srv = RemoteAudioServer(str(robot), port=port, host="127.0.0.1",
                            log=lambda lvl, txt: logs.append((lvl, txt)))
    srv.set_manifest(manifest)
    srv.start()
    clock = [100.0]
    player = AudioPlayer("remote", clock=lambda: clock[0], remote=srv, latency_s=0.25,
                         ack_timeout_s=1.0)
    yield types.SimpleNamespace(robot=robot, laptop=laptop, entry=entry, srv=srv, port=port,
                                player=player, clock=clock, logs=logs, manifest=manifest)
    srv.close()


def connect(s, backend=None):
    backend = backend or FakeBackend()
    pl = lap.Player(backend, repo=str(s.laptop), out=lambda *a: None)
    t = threading.Thread(target=lap.run, args=("127.0.0.1", s.port, pl, 0.05))
    t.daemon = True
    t.start()
    assert wait_for(lambda: s.srv.status()["connected"])
    return backend


def test_remote_mode_needs_a_server():
    with pytest.raises(AudioError, match="RemoteAudioServer"):
        AudioPlayer("remote")


def test_without_player_the_stimulus_is_an_error(setup):
    s = setup
    assert s.srv.problems() and "no audio player" in s.srv.problems()[0]
    tm = s.player.play_stimulus(s.entry)
    assert tm["errors"] and "no audio player connected" in tm["errors"][0]
    assert tm["chime_onset"] is None and tm["finished"]


def test_connected_player_plays_combined_stimulus_and_acks(setup):
    s = setup
    backend = connect(s)
    assert wait_for(lambda: s.srv.status()["ready"]), s.srv.status()
    assert s.srv.problems() == []
    tm = s.player.play_stimulus(s.entry)
    assert tm["errors"] == []
    assert tm["chime_onset"] == pytest.approx(100.25)            # send time + latency
    assert tm["message_onset"] == pytest.approx(100.65)
    assert tm["t0"] == pytest.approx(100.95)
    assert tm["message_end"] == pytest.approx(101.15)
    assert wait_for(lambda: s.player.timing().get("remote_ack"))
    assert s.player.timing()["remote_rtt_s"] is not None
    assert len(backend.played) == 1
    w = wave.open(backend.played[0], "rb")                     # chime + silence + message
    assert w.getnframes() == pytest.approx(8000 * (0.4 + 0.5), abs=2)
    w.close()


def test_different_file_on_the_laptop_is_refused(setup):
    s = setup
    write_wav(str(s.laptop / "stimuli" / "I_R.wav"), 0.5, value=7)      # other recording
    connect(s)
    assert wait_for(lambda: s.srv.status()["problems"] and
                    "differs" in " ".join(s.srv.status()["problems"]))
    assert not s.srv.status()["ready"]
    assert "not ready" in s.srv.problems()[0]
    tm = s.player.play_stimulus(s.entry)
    assert tm["errors"]


def test_player_failure_becomes_a_trial_error(setup):
    s = setup
    connect(s)
    assert wait_for(lambda: s.srv.status()["ready"])
    os.remove(str(s.laptop / "stimuli" / "I_R.wav"))           # vanished after the hello
    shutil.rmtree(lap.CACHE, ignore_errors=True)
    s.player.play_stimulus(s.entry)
    assert wait_for(lambda: any("remote player" in e for e in s.player.timing()["errors"]))


def test_missing_ack_is_an_error(setup):
    s = setup

    class Mute(lap.Player):
        def play(self, msg):
            return None                                       # never answers

    pl = Mute(FakeBackend(), repo=str(s.laptop), out=lambda *a: None)
    t = threading.Thread(target=lap.run, args=("127.0.0.1", s.port, pl, 0.05))
    t.daemon = True
    t.start()
    assert wait_for(lambda: s.srv.status()["ready"])
    s.player.play_stimulus(s.entry)
    assert wait_for(lambda: any("no acknowledgement" in e
                                for e in s.player.timing()["errors"]), 3.0)


def test_stop_and_sync_chime(setup):
    s = setup
    backend = connect(s)
    assert wait_for(lambda: s.srv.status()["ready"])
    res = s.player.play_file(s.manifest.sync_chime_file)
    assert res["error"] is None and res["onset"] == pytest.approx(100.25)
    ack = s.srv.wait_ack(res["remote_id"], 2.0)
    assert ack and ack["ok"]
    assert backend.played[-1].endswith("sync.wav")
    s.player.stop()
    assert wait_for(lambda: backend.stops == 1)


def test_disconnect_is_noticed(setup):
    s = setup
    c = socket.create_connection(("127.0.0.1", s.port))
    assert wait_for(lambda: s.srv.status()["connected"])
    c.close()
    assert wait_for(lambda: not s.srv.status()["connected"])
    assert "no audio player" in s.srv.problems()[0]
