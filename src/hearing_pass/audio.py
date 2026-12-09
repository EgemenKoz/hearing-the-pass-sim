"""Non-blocking stimulus playback with stamped onsets (docs/INTERFACES.md section 2, ``audio.py``).

``AudioPlayer(mode, device, clock)`` plays one stimulus = chime, then the message
``chime_to_message_s`` after the chime onset, and keeps a timing dict with the onsets measured on
``clock`` (a callable returning ROS time in s; ``rospy.get_time`` on the robot / in sim).

Modes
    ``log``         no sound; nominal times (chime onset = call time). Sim default.
    ``aplay``       ``aplay -q -D <device> <file>`` in a subprocess (robot: USB speaker, device
                    from ``audio.aplay_device``). Onsets are stamped on ``clock`` right after the
                    process has been started (the ALSA output latency of the device is NOT
                    included; measure it once with the sync chime and a camera / microphone).
    ``remote``      the robot sends play commands over TCP to ``tools/laptop_audio_player.py`` on
                    the operator's laptop (e.g. a Bluetooth speaker); ``audio_remote.py``. Onsets
                    are the send time + ``latency_s`` (``audio.remote_latency_s``, MEASURE); the
                    player's acknowledgement (or its absence) is checked, a failure is an
                    ``errors`` entry like an aplay failure.
    ``sound_play``  not installed on the robot: raises ``AudioError`` at construction.

aplay streams (``stream``):
    ``combined`` (default)  chime, silence and message are rendered into ONE WAV per stimulus
                    (cached, see ``prepare``) and played by ONE aplay process: the message starts
                    exactly ``chime_to_message_s`` after the chime (sample-accurate), and the
                    device is opened only once (a ``plughw:`` device is exclusive, so a second
                    aplay can fail with "Device or resource busy" while the chime still drains).
                    message_onset = chime onset + chime_to_message_s. Falls back to ``separate``
                    (recorded in ``timing()["warnings"]``) when the two WAVs cannot be joined
                    (different formats, unreadable, chime longer than chime_to_message_s).
    ``separate``    the chime process is started in ``play_stimulus``, the message process by a
                    worker thread ``chime_to_message_s`` later (message onset stamped at start).

Playback never blocks the caller (the pass controller keeps controlling); ``stop()`` only
signals and terminates the processes, it never waits. Problems (missing file, aplay not found,
non-zero exit) never raise during a trial: they are collected in ``timing()["errors"]`` so the
controller can log an event and mark the trial invalid.

Usage::

    from hearing_pass.audio import AudioPlayer
    player = AudioPlayer("aplay", device="plughw:CARD=Device,DEV=0", clock=rospy.get_time)
    tm = player.play_stimulus(manifest.stimuli["I_R"])   # returns at once
    ...
    tm = player.timing()     # chime_onset, message_onset, t0, message_end (None until known),
                             # nominal {...}, errors [...], finished (bool)

Python 3.8 compatible; stdlib only (runs in the robot's ROS container).
"""
from __future__ import annotations

import hashlib
import os
import shutil
import subprocess
import tempfile
import threading
import time
import wave

from . import conventions as conv

AUDIO_MODES = conv.AUDIO_MODES


class AudioError(RuntimeError):
    """Audio cannot be used at all (unknown mode, sound_play requested, aplay not installed)."""


def _get(entry, key, default=None):
    if entry is None:
        return default
    if isinstance(entry, dict):
        return entry.get(key, default)
    return getattr(entry, key, default)


def _num(value):
    if value is None or isinstance(value, bool):
        return None
    try:
        return float(value)
    except (TypeError, ValueError):
        return None


def nominal_times(t_chime, chime_to_message_s, word_end_s, duration_s):
    """Nominal timeline from a chime onset: dict chime_onset, message_onset, t0, message_end
    (message_end None when ``duration_s`` is unknown)."""
    onset = float(t_chime) + float(chime_to_message_s or 0.0)
    return {
        "chime_onset": float(t_chime),
        "message_onset": onset,
        "t0": onset + float(word_end_s or 0.0),
        "message_end": None if duration_s is None else onset + float(duration_s),
    }


def combined_wav(chime_file, message_file, chime_to_message_s, out_dir):
    """Render chime + silence + message into one WAV (onset of the message exactly
    ``chime_to_message_s`` after the first chime sample). Cached in ``out_dir`` by content.
    Returns the path; raises ``ValueError`` when the files cannot be joined."""
    c2m = float(chime_to_message_s)
    st_c, st_m = os.stat(chime_file), os.stat(message_file)
    key = "%s|%d|%d|%s|%d|%d|%.6f" % (os.path.abspath(chime_file), st_c.st_size,
                                      int(st_c.st_mtime), os.path.abspath(message_file),
                                      st_m.st_size, int(st_m.st_mtime), c2m)
    name = "stim_%s.wav" % hashlib.sha1(key.encode("utf-8")).hexdigest()[:16]
    path = os.path.join(out_dir, name)
    if os.path.isfile(path):
        return path
    try:
        wc = wave.open(chime_file, "rb")
        wm = wave.open(message_file, "rb")
    except (wave.Error, EOFError, OSError) as exc:
        raise ValueError("cannot read WAV: %s" % exc)
    try:
        fc = (wc.getnchannels(), wc.getsampwidth(), wc.getframerate())
        fm = (wm.getnchannels(), wm.getsampwidth(), wm.getframerate())
        if fc != fm:
            raise ValueError("chime %s and message %s have different formats %s vs %s"
                             % (chime_file, message_file, fc, fm))
        if wc.getcomptype() != "NONE" or wm.getcomptype() != "NONE":
            raise ValueError("compressed WAV")
        nch, sw, rate = fc
        chime = wc.readframes(wc.getnframes())
        msg = wm.readframes(wm.getnframes())
    finally:
        wc.close()
        wm.close()
    gap_frames = int(round(c2m * rate)) - len(chime) // (nch * sw)
    if gap_frames < 0:
        raise ValueError("chime (%.3f s) is longer than chime_to_message_s (%.3f s)"
                         % (len(chime) / float(nch * sw * rate), c2m))
    silence = (b"\x80" if sw == 1 else b"\x00") * (gap_frames * nch * sw)
    if not os.path.isdir(out_dir):
        os.makedirs(out_dir)
    tmp = path + ".tmp%d" % os.getpid()
    w = wave.open(tmp, "wb")
    try:
        w.setnchannels(nch)
        w.setsampwidth(sw)
        w.setframerate(rate)
        w.writeframes(chime + silence + msg)
    finally:
        w.close()
    os.replace(tmp, path)
    return path


def _default_cache_dir():
    return os.path.join(tempfile.gettempdir(), "hearing_pass_audio")


def _default_spawn(cmd):
    return subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                            stderr=subprocess.PIPE)


class AudioPlayer(object):
    """See the module docstring.

    Parameters
    ----------
    mode : ``log`` | ``aplay`` | ``sound_play``
    device : ALSA device for ``aplay -D`` (``audio.aplay_device``)
    clock : callable returning the current time in s (default ``time.time``)
    aplay_cmd : aplay executable
    check : with ``aplay``, verify at construction that the executable exists
    spawn : callable ``spawn(cmd_list) -> Popen-like`` (tests inject a fake)
    sleep : callable used by the worker thread while waiting (default ``time.sleep``)
    poll_s : worker-thread polling step (s) while waiting for the message onset
    stream : ``combined`` | ``separate`` (aplay mode, see the module docstring)
    cache_dir : where combined WAVs are written (default: <tmp>/hearing_pass_audio)
    remote : ``audio_remote.RemoteAudioServer`` (required for mode ``remote``)
    latency_s : remote mode: assumed delay from sending a command to the first sample at the
        laptop's speaker (``audio.remote_latency_s``)
    ack_timeout_s : remote mode: no acknowledgement within this time -> error
    """

    def __init__(self, mode="log", device="default", clock=None, aplay_cmd="aplay", check=True,
                 spawn=None, sleep=None, poll_s=0.002, stream="combined", cache_dir=None,
                 remote=None, latency_s=0.0, ack_timeout_s=1.0):
        mode = str(mode)
        if mode not in AUDIO_MODES:
            raise AudioError("audio mode must be one of %s, got %r" % (AUDIO_MODES, mode))
        if mode == "sound_play":
            raise AudioError("audio mode 'sound_play' is not available: the robot (Jetson Orin "
                             "container) has no sound_play package. Use audio.mode: aplay with "
                             "audio.aplay_device set to the USB speaker (aplay -L), or 'log'.")
        if mode == "remote" and remote is None:
            raise AudioError("audio mode 'remote' needs a RemoteAudioServer")
        self.mode = mode
        self.remote = remote
        self.latency_s = float(latency_s or 0.0)
        self.ack_timeout_s = float(ack_timeout_s)
        self.device = str(device) if device else "default"
        self.clock = clock if clock is not None else time.time
        self.aplay_cmd = str(aplay_cmd)
        self._spawn = spawn if spawn is not None else _default_spawn
        self._sleep = sleep if sleep is not None else time.sleep
        self.poll_s = float(poll_s)
        if stream not in ("combined", "separate"):
            raise AudioError("audio stream must be 'combined' or 'separate', got %r" % (stream,))
        self.stream = stream
        self.cache_dir = cache_dir or _default_cache_dir()
        self._combined = {}
        if mode == "aplay" and check and spawn is None and shutil.which(self.aplay_cmd) is None:
            raise AudioError("'%s' not found on PATH: install alsa-utils in the robot container "
                             "or use audio.mode: log" % self.aplay_cmd)
        self._lock = threading.Lock()
        self._cur = None             # current playback: {"timing", "procs", "stop"}
        self._misc_procs = []        # play_file (sync chime)
        self._thread = None

    # ------------------------------------------------------------------ helpers
    def command(self, path):
        """The aplay command line for one file."""
        return [self.aplay_cmd, "-q", "-D", self.device, str(path)]

    # every playback has its own state dict, so a worker that outlives stop() (it is never
    # joined) cannot write into the timing of the next stimulus
    def _add_error(self, st, text):
        with self._lock:
            st["timing"]["errors"].append(str(text))

    def _set(self, st, **kw):
        with self._lock:
            st["timing"].update(kw)

    def _start_proc(self, st, path, what):
        """Start aplay for ``path``; returns (onset, proc) or (None, None) after logging an error."""
        if not path:
            self._add_error(st, "%s: no file given" % what)
            return None, None
        if not os.path.isfile(str(path)):
            self._add_error(st, "%s: file not found: %s" % (what, path))
            return None, None
        if st["stop"].is_set():
            return None, None
        try:
            proc = self._spawn(self.command(path))
        except Exception as exc:  # OSError, ValueError ...: never crash mid-trial
            self._add_error(st, "%s: could not start %s: %s" % (what, self.aplay_cmd, exc))
            return None, None
        onset = float(self.clock())
        with self._lock:
            st["procs"].append((what, path, proc))
        if st["stop"].is_set():          # stop() ran while we were spawning
            try:
                proc.terminate()
            except Exception:
                pass
        return onset, proc

    def _combined_file(self, entry):
        """Path of the combined chime+message WAV of ``entry`` (built on first use), or raises
        ValueError."""
        chime, msg = _get(entry, "chime_file"), _get(entry, "file")
        c2m = _num(_get(entry, "chime_to_message_s")) or 0.0
        if not chime or not msg:
            raise ValueError("chime_file or file missing")
        if not os.path.isfile(str(chime)) or not os.path.isfile(str(msg)):
            raise ValueError("file not found: %s / %s" % (chime, msg))
        key = (str(chime), str(msg), c2m)
        path = self._combined.get(key)
        if path is None or not os.path.isfile(path):
            path = combined_wav(str(chime), str(msg), c2m, self.cache_dir)
            self._combined[key] = path
        return path

    def prepare(self, entries):
        """Build the combined WAVs ahead of the trials (aplay + combined only), so nothing is
        rendered in the control loop. Returns a list of problem texts (empty = all fine)."""
        if self.mode != "aplay" or self.stream != "combined":
            return []
        if isinstance(entries, dict):
            entries = list(entries.values())
        problems = []
        for e in entries:
            try:
                self._combined_file(e)
            except (ValueError, OSError) as exc:
                problems.append("%s: no combined chime+message WAV (%s); the two files will be "
                                "played by two aplay processes" % (_get(e, "id"), exc))
        return problems

    # ------------------------------------------------------------------ API
    def play_stimulus(self, entry):
        """Start the chime and schedule the message; returns the timing dict at once.

        ``entry``: a stimuli manifest entry (dict with ``id, file, chime_file,
        chime_to_message_s, word_end_s, duration_s``). Keys of the returned dict:
        ``mode, stimulus_id, file, chime_file, chime_to_message_s, word_end_s, duration_s,
        t_call, chime_onset, message_onset, t0, message_end`` (None until known),
        ``nominal`` (times computed from the call time), ``measured`` (True in aplay mode),
        ``errors`` (list of text), ``finished`` (all processes done / log: True).
        """
        if self.busy():
            self.stop()
        t_call = float(self.clock())
        c2m = _num(_get(entry, "chime_to_message_s")) or 0.0
        we = _num(_get(entry, "word_end_s")) or 0.0
        dur = _num(_get(entry, "duration_s"))
        timing = {
            "mode": self.mode,
            "stimulus_id": _get(entry, "id"),
            "file": _get(entry, "file"),
            "chime_file": _get(entry, "chime_file"),
            "chime_to_message_s": c2m,
            "word_end_s": we,
            "duration_s": dur,
            "t_call": t_call,
            "nominal": nominal_times(t_call, c2m, we, dur),
            "chime_onset": None,
            "message_onset": None,
            "t0": None,
            "message_end": None,
            "measured": self.mode == "aplay",
            "stream": None if self.mode != "aplay" else self.stream,
            "errors": [],
            "warnings": [],
            "finished": False,
        }
        if dur is None:
            timing["errors"].append("duration_s of the message is unknown (WAV missing?)")
        st = {"timing": timing, "procs": [], "stop": threading.Event()}
        with self._lock:
            self._cur = st
        if self.mode == "remote":
            return self._play_remote(st, entry, t_call, c2m, we, dur)
        if self.mode == "log":
            nom = nominal_times(t_call, c2m, we, dur)
            if nom["message_end"] is None:
                nom["message_end"] = nom["t0"]
            self._set(st, chime_onset=nom["chime_onset"], message_onset=nom["message_onset"],
                      t0=nom["t0"], message_end=nom["message_end"], finished=True)
            return self.timing()

        if self.stream == "combined":
            try:
                path = self._combined_file(entry)
            except (ValueError, OSError) as exc:
                path = None
                timing["warnings"].append("combined WAV not available (%s): chime and message "
                                          "played by two aplay processes" % exc)
                timing["stream"] = "separate"
            if path is not None:
                onset, _ = self._start_proc(st, path, "stimulus")
                if onset is not None:
                    m_on = onset + c2m
                    end = m_on + (dur if dur is not None else we)
                    self._set(st, chime_onset=onset, message_onset=m_on, t0=m_on + we,
                              message_end=end, combined_file=path)
                self._thread = threading.Thread(target=self._wait_procs, args=(st,),
                                                name="audio_player")
                self._thread.daemon = True
                self._thread.start()
                return self.timing()

        # separate: chime now (in the caller's thread, a fork+exec), message from the worker
        chime_file = _get(entry, "chime_file")
        chime_onset = None
        if chime_file:
            chime_onset, _ = self._start_proc(st, chime_file, "chime")
        self._set(st, chime_onset=chime_onset)
        t_ref = chime_onset if chime_onset is not None else t_call
        self._thread = threading.Thread(target=self._worker,
                                        args=(st, _get(entry, "file"), t_ref + c2m, we, dur),
                                        name="audio_player")
        self._thread.daemon = True
        self._thread.start()
        return self.timing()

    def _play_remote(self, st, entry, t_call, c2m, we, dur):
        """Remote mode: one play command (chime + message on the laptop); onsets are nominal
        from the send time + ``latency_s``; the acknowledgement is checked by a watcher."""
        chime, msg = _get(entry, "chime_file"), _get(entry, "file")
        for what, path in (("chime", chime), ("message", msg)):
            if path and not os.path.isfile(str(path)):
                self._add_error(st, "%s: file not found: %s" % (what, path))
        if not msg:
            self._add_error(st, "message: no file given")
        if st["timing"]["errors"]:
            self._set(st, finished=True)
            return self.timing()

        def on_ack(ack, rtt):
            if ack.get("ok"):
                self._set(st, remote_ack=True, remote_rtt_s=rtt)
            else:
                self._add_error(st, "remote player: %s" % (ack.get("error") or "play failed"))

        cid, err = self.remote.play("stimulus", on_ack=on_ack, chime=chime, message=msg,
                                    c2m=c2m, label=_get(entry, "id"))
        if err:
            self._add_error(st, "remote player: %s" % err)
            self._set(st, finished=True)
            return self.timing()
        t_send = float(self.clock())
        nom = nominal_times(t_send + self.latency_s, c2m, we, dur)
        if nom["message_end"] is None:
            nom["message_end"] = nom["t0"]
        self._set(st, chime_onset=nom["chime_onset"], message_onset=nom["message_onset"],
                  t0=nom["t0"], message_end=nom["message_end"], remote_id=cid, remote_ack=False,
                  remote_latency_s=self.latency_s, finished=True)

        def watch():
            ack = self.remote.wait_ack(cid, self.ack_timeout_s)
            if ack is None and not st["stop"].is_set():
                self._add_error(st, "remote player: no acknowledgement within %.1f s"
                                % self.ack_timeout_s)

        t = threading.Thread(target=watch, name="audio_ack")
        t.daemon = True
        t.start()
        return self.timing()

    def _worker(self, st, msg_file, t_message, word_end_s, duration_s):
        stop = st["stop"]
        while not stop.is_set():
            rem = t_message - float(self.clock())
            if rem <= 0.0:
                break
            self._sleep(min(rem, self.poll_s))
        if stop.is_set():
            self._set(st, finished=True)
            return
        onset, _ = self._start_proc(st, msg_file, "message")
        if onset is not None:
            end = None if duration_s is None else onset + duration_s
            if end is None:
                end = onset + word_end_s
            self._set(st, message_onset=onset, t0=onset + word_end_s, message_end=end)
        self._wait_procs(st)

    def _wait_procs(self, st):
        """Wait for every process of the playback and check the exit codes."""
        stop = st["stop"]
        with self._lock:
            procs = list(st["procs"])
        for what, path, proc in procs:
            try:
                _, err = proc.communicate()
            except Exception as exc:
                self._add_error(st, "%s: waiting for %s failed: %s" % (what, self.aplay_cmd, exc))
                continue
            rc = proc.returncode
            if rc not in (0, None) and not stop.is_set():
                text = err.decode("utf-8", "replace").strip() if isinstance(err, bytes) else err
                self._add_error(st, "%s: %s exited with code %s%s"
                                % (what, self.aplay_cmd, rc, (": " + text) if text else ""))
        self._set(st, finished=True, proc_end=float(self.clock()))

    def play_file(self, path, label="sync_chime"):
        """Play one file (e.g. the sync chime) without blocking. Returns
        ``{"file", "label", "onset", "error"}`` (log mode: onset = call time, no sound)."""
        if self.mode == "log":
            return {"file": path, "label": label, "onset": float(self.clock()), "error": None}
        if self.mode == "remote":
            if not path or not os.path.isfile(str(path)):
                return {"file": path, "label": label, "onset": None,
                        "error": "file not found: %s" % path}
            cid, err = self.remote.play("file", path=path, label=label)
            if err:
                return {"file": path, "label": label, "onset": None, "error": err}
            return {"file": path, "label": label, "remote_id": cid, "error": None,
                    "onset": float(self.clock()) + self.latency_s}
        if not path or not os.path.isfile(str(path)):
            return {"file": path, "label": label, "onset": None,
                    "error": "file not found: %s" % path}
        try:
            proc = self._spawn(self.command(path))
        except Exception as exc:
            return {"file": path, "label": label, "onset": None,
                    "error": "could not start %s: %s" % (self.aplay_cmd, exc)}
        onset = float(self.clock())
        with self._lock:
            self._misc_procs = [p for p in self._misc_procs if p.poll() is None] + [proc]
        return {"file": path, "label": label, "onset": onset, "error": None}

    def timing(self):
        """Copy of the timing dict of the current / last stimulus (None before the first)."""
        with self._lock:
            if self._cur is None:
                return None
            tm = self._cur["timing"]
            out = dict(tm)
            out["errors"] = list(tm["errors"])
            out["warnings"] = list(tm["warnings"])
            out["nominal"] = dict(tm["nominal"])
            return out

    def busy(self):
        """True while a stimulus plays (aplay mode: worker thread alive and not stopped)."""
        t = self._thread
        st = self._cur
        return (t is not None and t.is_alive() and st is not None
                and not st["stop"].is_set())

    def stop(self, wait_s=0.0):
        """Stop the current playback (terminate the aplay processes). Safe to call any time.

        Never blocks by default: it is called inside the control step of a safety stop / abort,
        before the braking command is published. ``wait_s`` > 0 (shutdown only) joins the worker
        thread for at most that long."""
        with self._lock:
            st = self._cur
            procs = [] if st is None else list(st["procs"])
            procs += [("misc", None, p) for p in self._misc_procs]
        if st is not None:
            st["stop"].set()
        if self.mode == "remote" and self.remote is not None:
            self.remote.stop_playback()
        for _, _, proc in procs:
            try:
                if proc.poll() is None:
                    proc.terminate()
            except Exception:
                pass
        t = self._thread
        if wait_s and t is not None and t.is_alive() and t is not threading.current_thread():
            t.join(timeout=float(wait_s))
