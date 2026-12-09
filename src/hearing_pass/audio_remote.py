"""Remote audio: the pass controller (robot) sends play commands over TCP to a player on the
operator's laptop, which plays them on its speaker (e.g. a Bluetooth speaker carried on the robot).

Used by ``AudioPlayer(mode="remote")`` (``audio.mode: remote``). The robot is the TCP server
(``audio.remote_port``, default 5577; the moborobo_nav container uses the host network), the
laptop runs ``tools/laptop_audio_player.py --host <robot ip>`` and connects to it. One player at
a time: a new connection replaces the old one.

Protocol: one JSON object per line (UTF-8), both directions.

  robot -> laptop
    {"cmd": "hello", "files": [{"path": <repo-relative>, "sha1": ...}, ...],
     "stimuli": [{"id", "chime", "message", "c2m"}, ...]}      on connect
    {"cmd": "play", "id": n, "kind": "stimulus", "chime": <rel>, "message": <rel>, "c2m": s,
     "label": ...}                                            chime, then message c2m s later
    {"cmd": "play", "id": n, "kind": "file", "path": <rel>, "label": ...}   e.g. sync chime
    {"cmd": "stop"}                                           stop what is playing
    {"cmd": "ping", "id": n}

  laptop -> robot
    {"hello_ack": true, "problems": [...], "player": "..."}   file check (missing / sha1 differs)
    {"ack": n, "ok": true|false, "error": null|text}          right after playback started
    {"pong": n}

Paths are relative to the repository root, so the laptop must have the same commit (the sha1
check in the hello catches a different recording). Timing: the controller cannot see when the
laptop's speaker really sounds; it stamps chime_onset = send time + ``audio.remote_latency_s``
(MEASURE once: Bluetooth adds ~0.1-0.3 s). The round-trip time of each command is recorded.

Python 3.8 compatible; stdlib only (runs in the robot's ROS container and on Windows).
"""
from __future__ import annotations

import hashlib
import json
import os
import socket
import threading
import time

DEFAULT_PORT = 5577
PING_S = 1.0           # ping period
DEAD_S = 4.0           # no message from the player for this long -> disconnected


def file_sha1(path, _cache={}):
    """sha1 of a file's bytes (cached by path, size, mtime)."""
    st = os.stat(path)
    key = (os.path.abspath(path), st.st_size, int(st.st_mtime))
    h = _cache.get(key)
    if h is None:
        d = hashlib.sha1()
        with open(path, "rb") as f:
            for block in iter(lambda: f.read(1 << 16), b""):
                d.update(block)
        h = _cache[key] = d.hexdigest()
    return h


def rel_path(path, repo_root):
    """Repo-relative path with forward slashes (the laptop may be Windows)."""
    return os.path.relpath(os.path.abspath(path), os.path.abspath(repo_root)).replace(os.sep, "/")


def encode(obj):
    return (json.dumps(obj, sort_keys=True, separators=(",", ":")) + "\n").encode("utf-8")


class LineReader(object):
    """Split a byte stream into JSON objects (bad lines are skipped)."""

    def __init__(self):
        self.buf = b""

    def feed(self, data):
        self.buf += data
        out = []
        while b"\n" in self.buf:
            line, self.buf = self.buf.split(b"\n", 1)
            line = line.strip()
            if not line:
                continue
            try:
                obj = json.loads(line.decode("utf-8"))
            except ValueError:
                continue
            if isinstance(obj, dict):
                out.append(obj)
        return out


class RemoteAudioServer(object):
    """TCP server on the robot; see the module docstring.

    ``repo_root``: paths are sent relative to it. ``log(level, text)``: logging callback
    (level ``info`` | ``warn`` | ``error``). ``hello``: dict sent to every new player (built by
    ``set_manifest``). Thread-safe; ``start()`` returns at once.
    """

    def __init__(self, repo_root, port=DEFAULT_PORT, host="0.0.0.0", log=None, clock=None):
        self.repo_root = os.path.abspath(repo_root)
        self.port = int(port)
        self.host = host
        self.log = log or (lambda level, text: None)
        self.clock = clock or time.time
        self._lock = threading.Lock()
        self._sock = None              # current client socket
        self._peer = None
        self._ready = False
        self._problems = ["no audio player connected"]
        self._last_rx = None
        self._next_id = 1
        self._pending = {}             # id -> {"t_send", "event", "ack", "cb"}
        self._done = {}                # id -> pending record after the answer (last 64)
        self._rtt = None
        self._hello = {"cmd": "hello", "files": [], "stimuli": []}
        self._listen = None
        self._stop = threading.Event()

    # ------------------------------------------------------------------ setup
    def set_manifest(self, manifest):
        """Files and stimuli the player must have (from a stimuli.Manifest)."""
        files, stimuli = {}, []
        for e in manifest.stimuli.values():
            ch, msg = e.get("chime_file"), e.get("file")
            for p in (ch, msg):
                if p and os.path.isfile(p):
                    files[rel_path(p, self.repo_root)] = file_sha1(p)
            stimuli.append({"id": e.get("id"), "chime": rel_path(ch, self.repo_root) if ch else None,
                            "message": rel_path(msg, self.repo_root) if msg else None,
                            "c2m": float(e.get("chime_to_message_s") or 0.0)})
        sc = getattr(manifest, "sync_chime_file", None)
        if sc and os.path.isfile(sc):
            files[rel_path(sc, self.repo_root)] = file_sha1(sc)
        with self._lock:
            self._hello = {"cmd": "hello", "stimuli": stimuli,
                           "files": [{"path": k, "sha1": v} for k, v in sorted(files.items())]}

    def start(self):
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s.bind((self.host, self.port))
        s.listen(2)
        s.settimeout(0.5)
        self._listen = s
        for target, name in ((self._accept_loop, "audio_accept"), (self._ping_loop, "audio_ping")):
            t = threading.Thread(target=target, name=name)
            t.daemon = True
            t.start()
        self.log("info", "remote audio: waiting for the laptop player on port %d "
                         "(tools/laptop_audio_player.py)" % self.port)

    def close(self):
        self._stop.set()
        self._drop("server closed")
        try:
            if self._listen is not None:
                self._listen.close()
        except OSError:
            pass

    # ------------------------------------------------------------------ status
    def status(self):
        with self._lock:
            return {"connected": self._sock is not None, "ready": self._ready,
                    "peer": self._peer, "problems": list(self._problems), "rtt_s": self._rtt}

    def problems(self):
        """Why a trial with sound cannot run now (empty = the player is connected and has every
        file)."""
        st = self.status()
        if not st["connected"]:
            return ["no audio player connected (run tools/laptop_audio_player.py on the laptop)"]
        if not st["ready"]:
            return ["audio player not ready: " + "; ".join(st["problems"] or ["no hello reply"])]
        return []

    # ------------------------------------------------------------------ commands
    def _send(self, obj):
        with self._lock:
            sock = self._sock
        if sock is None:
            return "no audio player connected"
        try:
            sock.sendall(encode(obj))
        except OSError as exc:
            self._drop("send failed: %s" % exc)
            return "send to the audio player failed: %s" % exc
        return None

    def play(self, kind, on_ack=None, **fields):
        """Send a play command. Returns ``(id, error)``; ``error`` is None when it was sent.
        ``on_ack(ack_dict, rtt_s)`` is called from the reader thread when the player answers."""
        probs = self.problems()
        if probs:
            return None, probs[0]
        with self._lock:
            cid = self._next_id
            self._next_id += 1
            self._pending[cid] = {"t_send": self.clock(), "event": threading.Event(),
                                  "ack": None, "cb": on_ack}
        cmd = {"cmd": "play", "id": cid, "kind": kind}
        for k, v in fields.items():
            if k in ("chime", "message", "path") and v:
                v = rel_path(v, self.repo_root)
            cmd[k] = v
        err = self._send(cmd)
        if err:
            with self._lock:
                self._pending.pop(cid, None)
            return None, err
        return cid, None

    def wait_ack(self, cid, timeout):
        """Block until the player answered command ``cid`` (or ``timeout``); returns the ack dict
        or None."""
        with self._lock:
            p = self._pending.get(cid) or self._done.get(cid)
        if p is None:
            return None
        p["event"].wait(timeout)
        return p["ack"]

    def stop_playback(self):
        return self._send({"cmd": "stop"})

    # ------------------------------------------------------------------ threads
    def _drop(self, why):
        with self._lock:
            sock, self._sock = self._sock, None
            peer, self._peer = self._peer, None
            self._ready = False
            self._problems = ["no audio player connected"]
            pending, self._pending = self._pending, {}
            for cid, p in pending.items():
                self._remember(cid, p)
        if sock is not None:
            try:
                sock.close()
            except OSError:
                pass
            self.log("warn", "remote audio: player %s disconnected (%s)" % (peer, why))
        for cid, p in pending.items():
            p["ack"] = {"ack": cid, "ok": False, "error": "player disconnected (%s)" % why}
            p["event"].set()
            if p["cb"] is not None:
                try:
                    p["cb"](p["ack"], None)
                except Exception:
                    pass

    def _accept_loop(self):
        while not self._stop.is_set():
            try:
                conn, addr = self._listen.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self._drop("replaced by a new connection")
            with self._lock:
                self._sock, self._peer = conn, "%s:%d" % addr
                self._ready = False
                self._problems = ["waiting for the player's file check"]
                self._last_rx = self.clock()
                hello = dict(self._hello)
            self.log("info", "remote audio: player connected from %s:%d" % addr)
            t = threading.Thread(target=self._read_loop, args=(conn,), name="audio_read")
            t.daemon = True
            t.start()
            self._send(hello)

    def _read_loop(self, conn):
        reader = LineReader()
        while not self._stop.is_set():
            try:
                data = conn.recv(4096)
            except OSError:
                data = b""
            with self._lock:
                current = conn is self._sock
            if not current:
                return
            if not data:
                self._drop("connection closed")
                return
            for msg in reader.feed(data):
                self._handle(msg)

    def _handle(self, msg):
        now = self.clock()
        with self._lock:
            self._last_rx = now
        if "hello_ack" in msg:
            probs = [str(p) for p in (msg.get("problems") or [])]
            with self._lock:
                self._ready = not probs
                self._problems = probs
            if probs:
                self.log("error", "remote audio: the laptop player cannot play every file: %s"
                         % "; ".join(probs))
            else:
                self.log("info", "remote audio: player ready (%s)" % msg.get("player", "?"))
        elif "ack" in msg:
            with self._lock:
                p = self._pending.pop(msg.get("ack"), None)
                if p is not None:
                    p["ack"] = msg
                    self._remember(msg.get("ack"), p)
            if p is None:
                return
            rtt = now - p["t_send"]
            p["event"].set()
            if p["cb"] is not None:
                try:
                    p["cb"](msg, rtt)
                except Exception:
                    pass
        elif "pong" in msg:
            with self._lock:
                p = self._pending.pop(("ping", msg.get("pong")), None)
                if p is not None:
                    self._rtt = now - p["t_send"]

    def _remember(self, cid, p):
        """Keep an answered command for a late ``wait_ack`` (call with the lock held)."""
        if isinstance(cid, tuple):
            return
        self._done[cid] = p
        while len(self._done) > 64:
            self._done.pop(min(self._done))

    def _ping_loop(self):
        n = 0
        while not self._stop.wait(PING_S):
            with self._lock:
                connected = self._sock is not None
                last = self._last_rx
            if not connected:
                continue
            if last is not None and self.clock() - last > DEAD_S:
                self._drop("no answer for %.0f s" % DEAD_S)
                continue
            n += 1
            with self._lock:
                self._pending[("ping", n)] = {"t_send": self.clock(), "event": threading.Event(),
                                              "ack": None, "cb": None}
                # forget old unanswered pings
                for k in [k for k in self._pending if isinstance(k, tuple) and k[1] < n - 5]:
                    self._pending.pop(k, None)
            self._send({"cmd": "ping", "id": n})
