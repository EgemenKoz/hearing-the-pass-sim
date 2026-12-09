#!/usr/bin/env python3
"""Laptop audio player for ``audio.mode: remote``: plays the robot's chime / messages on THIS
computer's speaker (e.g. a Bluetooth speaker carried on the robot).

The pass controller on the robot listens on ``audio.remote_port`` (5577); this script connects
to it, checks that every stimulus file in this repository copy is identical to the robot's
(sha1), and plays each command it receives. Keep it running during the whole session; it
reconnects by itself.

    python tools/laptop_audio_player.py                    # robot 192.168.137.251:5577
    python tools/laptop_audio_player.py --host 10.0.0.5 --port 5577
    python tools/laptop_audio_player.py --test             # play the sync chime here, no robot

Windows: plays through ``winsound`` on the default output device (make the Bluetooth speaker
the default device). While idle it loops a silent sound so the Bluetooth speaker does not go to
sleep and clip the start of the next chime (``--no-keepalive`` turns this off).
Linux / macOS: ``aplay`` / ``afplay`` (no keep-alive).

Protocol: src/hearing_pass/audio_remote.py. Python 3.8+, stdlib only.
"""
import argparse
import os
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
import wave

REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, os.path.join(REPO, "src"))
from hearing_pass.audio import combined_wav  # noqa: E402
from hearing_pass.audio_remote import DEFAULT_PORT, LineReader, encode, file_sha1  # noqa: E402

CACHE = os.path.join(tempfile.gettempdir(), "hearing_pass_laptop_audio")


def wav_duration(path):
    try:
        w = wave.open(path, "rb")
        try:
            return w.getnframes() / float(w.getframerate())
        finally:
            w.close()
    except (wave.Error, EOFError, OSError):
        return None


def silent_wav(path, seconds=1.0, rate=22050):
    if not os.path.isfile(path):
        os.makedirs(os.path.dirname(path), exist_ok=True)
        w = wave.open(path, "wb")
        try:
            w.setnchannels(1)
            w.setsampwidth(2)
            w.setframerate(rate)
            w.writeframes(struct.pack("<h", 0) * int(rate * seconds))
        finally:
            w.close()
    return path


class Backend(object):
    """Plays one file at a time without blocking."""

    def __init__(self, keepalive=True):
        self.win = sys.platform.startswith("win")
        self.keepalive = keepalive and self.win
        self.proc = None
        self.lock = threading.Lock()
        self.gen = 0
        if self.win:
            import winsound
            self.ws = winsound
        self.silence = silent_wav(os.path.join(CACHE, "silence_1s.wav"))
        self.idle()

    def name(self):
        if self.win:
            return "winsound (default output device)%s" % (" + keep-alive" if self.keepalive else "")
        return "afplay" if sys.platform == "darwin" else "aplay"

    def idle(self):
        if self.keepalive:
            self.ws.PlaySound(self.silence, self.ws.SND_FILENAME | self.ws.SND_ASYNC |
                              self.ws.SND_LOOP | self.ws.SND_NODEFAULT)

    def play(self, path):
        """Start ``path``; back to the keep-alive loop when it has finished."""
        with self.lock:
            self.gen += 1
            gen = self.gen
            if self.win:
                self.ws.PlaySound(path, self.ws.SND_FILENAME | self.ws.SND_ASYNC |
                                  self.ws.SND_NODEFAULT)
            else:
                self._kill()
                cmd = ["afplay", path] if sys.platform == "darwin" else ["aplay", "-q", path]
                self.proc = subprocess.Popen(cmd)
        dur = wav_duration(path)
        if self.keepalive and dur is not None:
            t = threading.Timer(dur + 0.3, self._back_to_idle, args=(gen,))
            t.daemon = True
            t.start()

    def _back_to_idle(self, gen):
        with self.lock:
            if gen == self.gen:
                self.idle()

    def _kill(self):
        if self.proc is not None and self.proc.poll() is None:
            self.proc.terminate()

    def stop(self):
        with self.lock:
            self.gen += 1
            if self.win:
                self.ws.PlaySound(None, self.ws.SND_PURGE)
            else:
                self._kill()
        self.idle()


class Player(object):
    def __init__(self, backend, repo=REPO, out=print):
        self.backend = backend
        self.repo = repo
        self.out = out
        self.stimuli = {}

    def local(self, rel):
        return os.path.join(self.repo, *str(rel).split("/"))

    def hello(self, msg):
        problems = []
        for f in msg.get("files") or []:
            p = self.local(f.get("path"))
            if not os.path.isfile(p):
                problems.append("missing on the laptop: %s" % f.get("path"))
            elif f.get("sha1") and file_sha1(p) != f.get("sha1"):
                problems.append("differs from the robot's copy (git pull / deploy the same "
                                "commit on both): %s" % f.get("path"))
        for s in msg.get("stimuli") or []:
            if s.get("chime") and s.get("message"):
                try:
                    self.combined(s["chime"], s["message"], s.get("c2m") or 0.0)
                except (ValueError, OSError):
                    pass          # played as two sounds then; not an error
        n = len(msg.get("files") or [])
        if problems:
            self.out("FILE CHECK FAILED (%d of %d files):\n  %s"
                     % (len(problems), n, "\n  ".join(problems)))
        else:
            self.out("file check OK: %d files identical to the robot's" % n)
        return {"hello_ack": True, "problems": problems, "player": self.backend.name()}

    def combined(self, chime_rel, msg_rel, c2m):
        return combined_wav(self.local(chime_rel), self.local(msg_rel), float(c2m), CACHE)

    def play(self, msg):
        kind = msg.get("kind")
        try:
            if kind == "stimulus":
                chime, message = msg.get("chime"), msg.get("message")
                c2m = float(msg.get("c2m") or 0.0)
                if not message or not os.path.isfile(self.local(message)):
                    raise ValueError("message file missing: %s" % message)
                if chime:
                    try:
                        path = self.combined(chime, message, c2m)
                        self.backend.play(path)
                    except ValueError:
                        self.backend.play(self.local(chime))
                        t = threading.Timer(c2m, self.backend.play, args=(self.local(message),))
                        t.daemon = True
                        t.start()
                else:
                    self.backend.play(self.local(message))
            elif kind == "file":
                p = self.local(msg.get("path"))
                if not os.path.isfile(p):
                    raise ValueError("file missing: %s" % msg.get("path"))
                self.backend.play(p)
            else:
                raise ValueError("unknown play kind %r" % kind)
        except Exception as exc:
            self.out("%s  PLAY FAILED %s: %s" % (time.strftime("%H:%M:%S"), msg.get("label"), exc))
            return {"ack": msg.get("id"), "ok": False, "error": str(exc)}
        self.out("%s  played %s %s" % (time.strftime("%H:%M:%S"), kind, msg.get("label") or ""))
        return {"ack": msg.get("id"), "ok": True, "error": None}

    def handle(self, msg):
        cmd = msg.get("cmd")
        if cmd == "hello":
            return self.hello(msg)
        if cmd == "play":
            return self.play(msg)
        if cmd == "stop":
            self.backend.stop()
            self.out("%s  stop" % time.strftime("%H:%M:%S"))
            return None
        if cmd == "ping":
            return {"pong": msg.get("id")}
        return None


def run(host, port, player, retry_s=2.0, once=False):
    last_err = None
    while True:
        try:
            s = socket.create_connection((host, port), timeout=3.0)
        except OSError as exc:
            if str(exc) != last_err:
                print("waiting for the pass controller at %s:%d (%s) - is it running with "
                      "audio_mode:=remote?" % (host, port, exc))
                last_err = str(exc)
            if once:
                return
            time.sleep(retry_s)
            continue
        last_err = None
        s.settimeout(None)
        s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        print("connected to the pass controller at %s:%d" % (host, port))
        reader = LineReader()
        try:
            while True:
                data = s.recv(4096)
                if not data:
                    break
                for msg in reader.feed(data):
                    reply = player.handle(msg)
                    if reply is not None:
                        s.sendall(encode(reply))
        except OSError as exc:
            print("connection lost: %s" % exc)
        finally:
            try:
                s.close()
            except OSError:
                pass
        print("disconnected; reconnecting ...")
        if once:
            return
        time.sleep(retry_s)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="192.168.137.251", help="robot IP (default %(default)s)")
    ap.add_argument("--port", type=int, default=DEFAULT_PORT)
    ap.add_argument("--no-keepalive", action="store_true",
                    help="do not loop silence while idle (Windows)")
    ap.add_argument("--test", action="store_true",
                    help="play the sync chime and one message here and exit (speaker check)")
    a = ap.parse_args()
    backend = Backend(keepalive=not a.no_keepalive)
    player = Player(backend)
    print("audio output: %s" % backend.name())
    if a.test:
        from hearing_pass.stimuli import load_manifest
        m = load_manifest(os.path.join(REPO, "stimuli", "manifest.yaml"))
        files = [m.sync_chime_file]
        e = sorted(m.stimuli.values(), key=lambda x: x["id"])[0]
        files.append(combined_wav(e["chime_file"], e["file"], e["chime_to_message_s"], CACHE))
        for f in files:
            print("playing %s" % f)
            backend.play(f)
            time.sleep((wav_duration(f) or 1.0) + 0.8)
        backend.stop()
        return
    try:
        run(a.host, a.port, player)
    except KeyboardInterrupt:
        print("bye")


if __name__ == "__main__":
    main()
