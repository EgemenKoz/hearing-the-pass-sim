"""Tests of hearing_pass.audio (no ROS, no sound card: aplay is replaced by a fake process)."""
import os
import threading
import time

import pytest

from hearing_pass.audio import AudioError, AudioPlayer, nominal_times
from hearing_pass.trial_logic import PassStateMachine, PersonEstimate


class FakeProc(object):
    def __init__(self, cmd, run_s=0.02, rc=0, err=b""):
        self.cmd = cmd
        self.t_start = time.monotonic()
        self.run_s = run_s
        self.returncode = None
        self._rc = rc
        self._err = err
        self.terminated = False

    def poll(self):
        if self.terminated:
            return self.returncode
        if time.monotonic() - self.t_start >= self.run_s:
            self.returncode = self._rc
        return self.returncode

    def communicate(self):
        while self.poll() is None:
            time.sleep(0.002)
        return None, self._err

    def terminate(self):
        self.terminated = True
        self.returncode = -15


class FakeSpawn(object):
    def __init__(self, rc=0, err=b"", raise_exc=None, run_s=0.02):
        self.procs = []
        self.rc, self.err, self.raise_exc, self.run_s = rc, err, raise_exc, run_s
        self.lock = threading.Lock()

    def __call__(self, cmd):
        if self.raise_exc is not None:
            raise self.raise_exc
        p = FakeProc(cmd, self.run_s, self.rc, self.err)
        with self.lock:
            self.procs.append(p)
        return p


@pytest.fixture
def wavs(tmp_path):
    chime = tmp_path / "chime.wav"
    msg = tmp_path / "I_R.wav"
    chime.write_bytes(b"RIFF")
    msg.write_bytes(b"RIFF")
    return {"id": "I_R", "chime_file": str(chime), "file": str(msg),
            "chime_to_message_s": 0.05, "word_end_s": 0.4, "duration_s": 0.7}


def wait_finished(player, timeout=3.0):
    t_end = time.monotonic() + timeout
    while time.monotonic() < t_end:
        tm = player.timing()
        if tm and tm["finished"]:
            return tm
        time.sleep(0.005)
    raise AssertionError("playback did not finish")


def test_nominal_times():
    n = nominal_times(10.0, 0.6, 1.2, 1.6)
    assert n == {"chime_onset": 10.0, "message_onset": 10.6, "t0": pytest.approx(11.8),
                 "message_end": pytest.approx(12.2)}
    assert nominal_times(0.0, 0.5, 1.0, None)["message_end"] is None


def test_log_mode_nominal_times_no_sound():
    now = [100.0]
    spawn = FakeSpawn()
    p = AudioPlayer("log", clock=lambda: now[0], spawn=spawn)
    tm = p.play_stimulus({"id": "A_L", "file": "x.wav", "chime_file": "c.wav",
                          "chime_to_message_s": 0.6, "word_end_s": 1.25, "duration_s": 1.9})
    assert spawn.procs == []
    assert tm["chime_onset"] == 100.0
    assert tm["message_onset"] == pytest.approx(100.6)
    assert tm["t0"] == pytest.approx(101.85)
    assert tm["message_end"] == pytest.approx(102.5)
    assert tm["finished"] and tm["errors"] == [] and tm["measured"] is False
    assert tm["stimulus_id"] == "A_L"
    assert p.play_file("sync.wav")["onset"] == 100.0


def test_log_mode_unknown_duration_is_an_error_not_a_crash():
    p = AudioPlayer("log", clock=lambda: 0.0)
    tm = p.play_stimulus({"id": "P_R", "file": "x.wav", "chime_to_message_s": 0.6,
                          "word_end_s": 1.0, "duration_s": None})
    assert tm["errors"] and tm["message_end"] == pytest.approx(1.6)


def test_sound_play_and_unknown_modes_raise():
    with pytest.raises(AudioError, match="sound_play"):
        AudioPlayer("sound_play")
    with pytest.raises(AudioError):
        AudioPlayer("speakers")


def test_aplay_missing_executable_raises_at_construction():
    with pytest.raises(AudioError, match="not found"):
        AudioPlayer("aplay", aplay_cmd="definitely_not_aplay_12345")


def test_aplay_plays_chime_then_message_non_blocking(wavs):
    # long fake playback and message delay: a blocking call would take at least one of them,
    # and a busy machine does not come near either
    wavs = dict(wavs, chime_to_message_s=0.5)
    spawn = FakeSpawn(run_s=1.0)
    p = AudioPlayer("aplay", device="plughw:CARD=Device,DEV=0", clock=time.monotonic,
                    spawn=spawn)
    t_call = time.monotonic()
    tm = p.play_stimulus(wavs)
    assert time.monotonic() - t_call < min(wavs["chime_to_message_s"], spawn.run_s)
    assert tm["chime_onset"] is not None and tm["message_onset"] is None
    assert len(spawn.procs) == 1 and spawn.procs[0].poll() is None   # chime still playing
    tm = wait_finished(p, timeout=10.0)
    assert tm["errors"] == []
    assert len(spawn.procs) == 2
    chime_cmd, msg_cmd = spawn.procs[0].cmd, spawn.procs[1].cmd
    assert chime_cmd == ["aplay", "-q", "-D", "plughw:CARD=Device,DEV=0", wavs["chime_file"]]
    assert msg_cmd[-1] == wavs["file"]
    assert tm["message_onset"] - tm["chime_onset"] >= wavs["chime_to_message_s"] - 1e-6
    assert tm["message_onset"] - tm["chime_onset"] < wavs["chime_to_message_s"] + 0.05
    assert tm["t0"] == pytest.approx(tm["message_onset"] + wavs["word_end_s"])
    assert tm["message_end"] == pytest.approx(tm["message_onset"] + wavs["duration_s"])
    assert tm["measured"] is True and "proc_end" in tm


def test_aplay_missing_file_is_reported(wavs):
    wavs = dict(wavs, file=wavs["file"] + ".missing")
    p = AudioPlayer("aplay", clock=time.monotonic, spawn=FakeSpawn())
    p.play_stimulus(wavs)
    tm = wait_finished(p)
    assert any("file not found" in e for e in tm["errors"])
    assert tm["message_onset"] is None and tm["chime_onset"] is not None


def test_aplay_spawn_failure_is_reported(wavs):
    p = AudioPlayer("aplay", clock=time.monotonic, spawn=FakeSpawn(raise_exc=OSError("boom")))
    tm = p.play_stimulus(wavs)
    assert tm["chime_onset"] is None
    tm = wait_finished(p)
    assert len(tm["errors"]) == 2 and all("boom" in e for e in tm["errors"])


def test_aplay_nonzero_exit_is_reported(wavs):
    p = AudioPlayer("aplay", clock=time.monotonic,
                    spawn=FakeSpawn(rc=1, err=b"aplay: main:831: audio open error"))
    p.play_stimulus(wavs)
    tm = wait_finished(p)
    assert any("exited with code 1" in e and "audio open error" in e for e in tm["errors"])


def test_stop_terminates_playback(wavs):
    spawn = FakeSpawn(run_s=5.0)
    p = AudioPlayer("aplay", clock=time.monotonic, spawn=spawn)
    p.play_stimulus(dict(wavs, chime_to_message_s=2.0))
    p.stop()
    assert all(pr.terminated for pr in spawn.procs)
    assert not p.busy()
    tm = p.timing()
    assert tm["message_onset"] is None and tm["errors"] == []


def test_state_machine_logs_measured_aplay_onsets(cfg, wavs):
    """The controller emits chime_onset / message_onset with the times stamped by the player."""
    clock = [0.0]
    spawn = FakeSpawn(run_s=0.0)

    def sleep(_s):          # the worker waits on the (simulated) clock: advance it ourselves
        time.sleep(0.001)

    player = AudioPlayer("aplay", clock=lambda: clock[0], spawn=spawn, sleep=sleep)
    sm = PassStateMachine(cfg, audio=player)
    req = {"trial_id": "P001_B1_T01", "walk_index": 1, "type": "robot", "message": "I",
           "side": "R", "stimulus_id": "I_R"}
    sm.start(0.0, req, wavs)
    sm.step(0.05, (-2.0, 0.0, 0.0), 0.0, PersonEstimate(1.2, 0.0, 0.05))      # robot start
    clock[0] = 1.0
    _, ev = sm.step(1.0, (0.0, 0.0, 0.0), 0.8, PersonEstimate(1.9, 0.0, 1.0))  # gap 1.9
    names = [e["event"] for e in ev]
    assert "trigger" in names and "chime_onset" in names
    clock[0] = 1.2
    t_end = time.monotonic() + 2.0
    while player.timing()["message_onset"] is None and time.monotonic() < t_end:
        time.sleep(0.002)
    _, ev = sm.step(1.2, (0.16, 0.0, 0.0), 0.8, PersonEstimate(2.1, 0.0, 1.2))
    on = [e for e in ev if e["event"] == "message_onset"]
    assert on and on[0]["t"] == pytest.approx(1.2) and on[0]["file"] == wavs["file"]
    player.stop()


def test_real_manifest_entry_in_log_mode():
    stimuli = pytest.importorskip("hearing_pass.stimuli")
    try:
        m = stimuli.load_manifest(check_files=False)
    except Exception as exc:  # manifest owned by T3; skip if not usable here
        pytest.skip("manifest not loadable: %s" % exc)
    e = m.stimuli["I_R"]
    p = AudioPlayer("log", clock=lambda: 5.0)
    tm = p.play_stimulus(e)
    assert tm["message_onset"] == pytest.approx(5.0 + e["chime_to_message_s"])
    assert tm["t0"] == pytest.approx(tm["message_onset"] + e["word_end_s"])
    assert tm["file"] == e["file"]


# ------------------------------------------------------------------ review fixes (FIX-T4)

import struct  # noqa: E402
import wave  # noqa: E402

from hearing_pass.audio import combined_wav  # noqa: E402


def write_wav(path, seconds, value, rate=48000, nch=1):
    n = int(round(seconds * rate))
    w = wave.open(str(path), "wb")
    w.setnchannels(nch)
    w.setsampwidth(2)
    w.setframerate(rate)
    w.writeframes(struct.pack("<h", value) * (n * nch))
    w.close()
    return str(path)


@pytest.fixture
def real_wavs(tmp_path):
    chime = write_wav(tmp_path / "chime.wav", 0.10, 1000)
    msg = write_wav(tmp_path / "I_R.wav", 0.30, -2000)
    return {"id": "I_R", "chime_file": chime, "file": msg, "chime_to_message_s": 0.20,
            "word_end_s": 0.25, "duration_s": 0.30}


class StuckProc(FakeProc):
    """aplay that does not react to terminate() (USB audio device in an error state)."""

    def __init__(self, cmd):
        FakeProc.__init__(self, cmd, run_s=2.0)

    def terminate(self):
        pass                                     # ignored

    def poll(self):
        return None if time.monotonic() - self.t_start < self.run_s else 0


def test_stop_never_blocks_the_control_thread(wavs):
    spawn = lambda cmd: StuckProc(cmd)           # noqa: E731
    p = AudioPlayer("aplay", clock=time.monotonic, spawn=spawn, stream="separate")
    p.play_stimulus(dict(wavs, chime_to_message_s=0.0))
    time.sleep(0.05)                             # worker now waits for the stuck process
    t = time.monotonic()
    p.stop()
    assert time.monotonic() - t < 0.05
    assert not p.busy()


def test_combined_stream_one_process_exact_onsets(real_wavs, tmp_path):
    spawn = FakeSpawn()
    p = AudioPlayer("aplay", clock=time.monotonic, spawn=spawn, cache_dir=str(tmp_path / "c"))
    assert p.prepare([real_wavs]) == []
    tm = p.play_stimulus(real_wavs)
    assert tm["stream"] == "combined"
    assert tm["message_onset"] - tm["chime_onset"] == pytest.approx(0.20)
    assert tm["t0"] == pytest.approx(tm["message_onset"] + 0.25)
    assert tm["message_end"] == pytest.approx(tm["message_onset"] + 0.30)
    tm = wait_finished(p)
    assert tm["errors"] == [] and len(spawn.procs) == 1
    path = spawn.procs[0].cmd[-1]
    assert path == tm["combined_file"]
    w = wave.open(path, "rb")
    rate, n = w.getframerate(), w.getnframes()
    data = w.readframes(n)
    w.close()
    assert n == int(round(0.20 * rate)) + int(round(0.30 * rate))
    samples = struct.unpack("<%dh" % n, data)
    k_chime, k_msg = int(round(0.10 * rate)), int(round(0.20 * rate))
    assert set(samples[:k_chime]) == {1000}
    assert set(samples[k_chime:k_msg]) == {0}
    assert set(samples[k_msg:]) == {-2000}


def test_combined_stream_falls_back_when_files_cannot_be_joined(real_wavs, tmp_path):
    other = write_wav(tmp_path / "msg44.wav", 0.3, 5, rate=44100)
    for entry in (dict(real_wavs, file=other),                    # different sample rate
                  dict(real_wavs, chime_to_message_s=0.05)):      # chime longer than c2m
        spawn = FakeSpawn()
        p = AudioPlayer("aplay", clock=time.monotonic, spawn=spawn,
                        cache_dir=str(tmp_path / "c2"))
        assert p.prepare([entry])
        p.play_stimulus(entry)
        tm = wait_finished(p)
        assert tm["stream"] == "separate" and tm["warnings"]
        assert len(spawn.procs) == 2


def test_combined_wav_is_cached(real_wavs, tmp_path):
    a = combined_wav(real_wavs["chime_file"], real_wavs["file"], 0.2, str(tmp_path))
    mtime = os.path.getmtime(a)
    b = combined_wav(real_wavs["chime_file"], real_wavs["file"], 0.2, str(tmp_path))
    assert a == b and os.path.getmtime(b) == mtime
    c = combined_wav(real_wavs["chime_file"], real_wavs["file"], 0.25, str(tmp_path))
    assert c != a


def test_old_worker_cannot_touch_the_next_stimulus(wavs):
    spawn = FakeSpawn(run_s=0.3)
    p = AudioPlayer("aplay", clock=time.monotonic, spawn=spawn, stream="separate")
    p.play_stimulus(dict(wavs, chime_to_message_s=0.0))
    time.sleep(0.02)
    p.stop()                                    # old worker still alive, not joined
    p.play_stimulus(dict(wavs, chime_to_message_s=1.0))
    time.sleep(0.4)                             # old worker has finished by now
    tm = p.timing()
    assert tm["finished"] is False and tm["message_onset"] is None and tm["errors"] == []
    p.stop()


def test_real_manifest_combined_files(tmp_path):
    stimuli = pytest.importorskip("hearing_pass.stimuli")
    try:
        m = stimuli.load_manifest(check_files=True)
    except Exception as exc:
        pytest.skip("manifest not loadable: %s" % exc)
    p = AudioPlayer("aplay", clock=time.monotonic, spawn=FakeSpawn(),
                    cache_dir=str(tmp_path))
    assert p.prepare(m.stimuli) == []
