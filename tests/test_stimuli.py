"""Tests for T3: stimulus manifest (src/hearing_pass/stimuli.py), placeholder generator and
scripts/stimuli_check.py. No ROS. Synthetic WAVs are written to pytest's tmp_path only."""
import ast
import importlib.util
import math
import os
import re
import shutil
import wave

import numpy as np
import pytest
import yaml

from hearing_pass import conventions
from hearing_pass import stimuli as stim

REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
STIM_DIR = os.path.join(REPO, "stimuli")
MANIFEST = os.path.join(STIM_DIR, "manifest.yaml")


def _load_script(name):
    path = os.path.join(REPO, "scripts", name + ".py")
    spec = importlib.util.spec_from_file_location("_t3_" + name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


gen = _load_script("make_placeholder_stimuli")
chk = _load_script("stimuli_check")


# ------------------------------------------------------------------------------------ helpers

def write_wav(path, x, rate=48000, channels=1, width=2):
    x = np.asarray(x, dtype=np.float64)
    if width == 2:
        data = np.round(np.clip(x, -1, 1) * 32767).astype("<i2")
    else:
        data = np.round((np.clip(x, -1, 1) * 127) + 128).astype(np.uint8)
    if channels == 2:
        data = np.repeat(data, 2)
    w = wave.open(str(path), "wb")
    w.setnchannels(channels)
    w.setsampwidth(width)
    w.setframerate(rate)
    w.writeframes(data.tobytes())
    w.close()


def speech_like(dur, end, freq, amp=0.5, rate=48000, lead=0.02):
    return gen.message_beep(dur, end, freq, rate) * (amp / gen.MESSAGE_PEAK) \
        if lead == gen.LEAD_S else _late(dur, end, freq, amp, rate, lead)


def _late(dur, end, freq, amp, rate, lead):
    x = np.zeros(int(round(dur * rate)))
    i0, i1 = int(round(lead * rate)), int(round(end * rate))
    t = np.arange(i1 - i0) / float(rate)
    x[i0:i1] = amp * np.sin(2 * np.pi * freq * t)
    return x


REAL_TIMES = {  # id -> (file, duration, word_end, freq)
    "P_R": ("msg_P.wav", 1.40, 1.25, 440.0),
    "P_L": ("msg_P.wav", 1.40, 1.25, 440.0),
    "I_R": ("msg_I_R.wav", 1.35, 1.22, 554.0),
    "I_L": ("msg_I_L.wav", 1.30, 1.18, 622.0),
    "A_R": ("msg_A_R.wav", 1.55, 1.42, 698.0),
    "A_L": ("msg_A_L.wav", 1.60, 1.47, 784.0),
}


def make_real_set(d, rate=48000, mutate=None, levels=None):
    """A complete NON-placeholder stimulus set (synthetic tones standing in for recordings, used
    only inside tmp_path) whose manifest passes --strict. ``mutate(raw)`` edits the YAML dict;
    ``levels`` maps file name -> linear amplitude."""
    d = str(d)
    levels = levels or {}
    done = set()
    entries = []
    for sid in conventions.STIMULUS_IDS:
        f, dur, we, fr = REAL_TIMES[sid]
        if f not in done:
            write_wav(os.path.join(d, f), speech_like(dur, we, fr, levels.get(f, 0.5), rate), rate)
            done.add(f)
        msg, side = conventions.parse_stimulus_id(sid)
        entries.append({"id": sid, "message": msg, "side": side,
                        "text": conventions.message_text(msg, side), "file": f,
                        "chime_file": "chime.wav", "chime_to_message_s": 0.6, "word_end_s": we,
                        "word_end_status": "measured", "placeholder": False})
    write_wav(os.path.join(d, "chime.wav"), gen.chime(0.4, rate), rate)
    write_wav(os.path.join(d, "sync_chime.wav"), gen.sync_chime(0.3, rate), rate)
    raw = {"version": 1, "placeholder": False, "chime_file": "chime.wav",
           "chime_placeholder": False, "sync_chime_file": "sync_chime.wav",
           "sync_chime_placeholder": False, "chime_to_message_s": 0.6, "stimuli": entries}
    if mutate:
        mutate(raw)
    path = os.path.join(d, "manifest.yaml")
    with open(path, "w") as fh:
        yaml.safe_dump(raw, fh, sort_keys=False)
    return path


def entry_of(raw, sid):
    return [e for e in raw["stimuli"] if e["id"] == sid][0]


# ------------------------------------------------------------------- shipped placeholder set

def test_shipped_manifest_loads_with_all_contract_fields():
    m = stim.load_manifest()
    assert list(m.stimuli) == list(conventions.STIMULUS_IDS)
    for sid, e in m.stimuli.items():
        for k in ("id", "message", "side", "text", "file", "chime_file", "chime_to_message_s",
                  "word_end_s", "duration_s"):
            assert k in e, (sid, k)
        assert e["id"] == sid
        assert conventions.stimulus_id(e["message"], e["side"]) == sid
        assert e["text"] == conventions.message_text(e["message"], e["side"])
        assert os.path.isabs(e["file"]) and os.path.isfile(e["file"])
        assert os.path.isabs(e["chime_file"]) and os.path.isfile(e["chime_file"])
        assert 0 < e["word_end_s"] < e["duration_s"]
        assert e["chime_to_message_s"] >= e["chime_duration_s"]
        assert 1.2 <= e["duration_s"] <= 1.65
    assert os.path.isfile(m.sync_chime_file)
    assert m.chime_file == m.stimuli["I_R"]["chime_file"]
    assert m.stimuli["P_R"]["file"] == m.stimuli["P_L"]["file"]


def test_shipped_set_is_flagged_placeholder_everywhere():
    m = stim.load_manifest(MANIFEST)
    assert m.placeholder
    assert m.any_placeholder()
    assert m.placeholder_ids() == list(conventions.STIMULUS_IDS)
    for sid, e in m.stimuli.items():
        assert m.is_placeholder(e) and m.is_placeholder(sid)
        assert os.path.basename(e["file"]).startswith("PLACEHOLDER_")
        assert e["word_end_status"] == "PLACEHOLDER"
    assert m.chime_is_placeholder() and m.sync_chime_is_placeholder()
    for f in os.listdir(STIM_DIR):
        if f.lower().endswith(".wav"):
            assert f.startswith("PLACEHOLDER_"), f


def test_shipped_manifest_has_no_content_problems():
    errors, warnings = stim.check_manifest(stim.load_manifest())
    assert errors == [] and warnings == []


def test_load_manifest_from_config(cfg):
    m = stim.load_manifest(cfg)
    assert m.path == os.path.normpath(MANIFEST)
    assert stim.manifest_path_from_config(cfg) == os.path.normpath(MANIFEST)
    assert stim.manifest_path_from_config(None) == stim.DEFAULT_MANIFEST_PATH


def test_placeholder_table_matches_manifest_and_files():
    m = stim.load_manifest()
    by_file = dict((name, (d, we, f)) for name, d, we, f in gen.MESSAGES)
    assert len(set(f for _, _, _, f in gen.MESSAGES)) == len(gen.MESSAGES)  # distinct pitches
    for sid, e in m.stimuli.items():
        d, we, _ = by_file[os.path.basename(e["file"])]
        assert e["word_end_s"] == pytest.approx(we)
        assert e["duration_s"] == pytest.approx(d, abs=1e-4)
        a = chk.analyse_wav(e["file"])
        assert a["sound_end_s"] == pytest.approx(we, abs=0.011)
    assert stim.wav_duration(m.chime_file) == pytest.approx(gen.CHIME[1], abs=1e-4)
    assert stim.wav_duration(m.sync_chime_file) == pytest.approx(gen.SYNC_CHIME[1], abs=1e-4)


def test_generator_is_deterministic_and_matches_shipped_files(tmp_path):
    assert gen.main(["--out-dir", str(tmp_path)]) == 0
    names = sorted(os.listdir(str(tmp_path)))
    assert names == sorted(f for f in os.listdir(STIM_DIR) if f.endswith(".wav"))
    for n in names:
        with open(os.path.join(str(tmp_path), n), "rb") as a, \
                open(os.path.join(STIM_DIR, n), "rb") as b:
            assert a.read() == b.read(), n
        inf = stim.wav_info(os.path.join(str(tmp_path), n))
        assert stim.wav_format_problems(inf) == []
    # no overwrite without --force
    before = os.path.getmtime(os.path.join(str(tmp_path), names[0]))
    gen.main(["--out-dir", str(tmp_path)])
    assert os.path.getmtime(os.path.join(str(tmp_path), names[0])) == before


def test_generator_44k(tmp_path):
    gen.main(["--out-dir", str(tmp_path), "--rate", "44100"])
    inf = stim.wav_info(os.path.join(str(tmp_path), "PLACEHOLDER_A_L.wav"))
    assert inf["sample_rate"] == 44100 and inf["channels"] == 1 and inf["bits"] == 16
    assert inf["duration_s"] == pytest.approx(1.60, abs=1e-4)


def test_checker_on_shipped_set_warns_and_strict_fails():
    r = chk.run_checks(MANIFEST)
    assert r["errors"] == []
    assert r["exit_code"] == chk.EXIT_WARN
    assert any("PLACEHOLDER" in w for w in r["warnings"])
    assert len(r["placeholders"]) == 8  # 6 stimuli + chime + sync chime
    assert r["loudness_spread_db"] < 0.2
    rs = chk.run_checks(MANIFEST, strict=True)
    assert rs["exit_code"] == chk.EXIT_ERROR
    assert any("PLACEHOLDER" in e for e in rs["errors"])
    assert chk.main(["--manifest", MANIFEST, "--quiet"]) == 1
    assert chk.main(["--manifest", MANIFEST, "--strict", "--quiet"]) == 2


# --------------------------------------------------------------------- non-placeholder sets

def test_clean_real_set_passes_strict(tmp_path):
    p = make_real_set(tmp_path)
    m = stim.load_manifest(p)
    assert not m.any_placeholder() and m.placeholder_ids() == []
    r = chk.run_checks(p, strict=True)
    assert r["errors"] == [] and r["warnings"] == [], r
    assert r["exit_code"] == chk.EXIT_OK
    jpath = os.path.join(str(tmp_path), "report.json")
    assert chk.main(["--manifest", p, "--strict", "--json", jpath, "--quiet"]) == 0
    assert os.path.isfile(jpath)


def test_unmeasured_word_end_is_a_placeholder(tmp_path):
    p = make_real_set(tmp_path, mutate=lambda raw: entry_of(raw, "A_L").update(
        word_end_status="PLACEHOLDER"))
    m = stim.load_manifest(p)
    assert m.placeholder_ids() == ["A_L"]
    assert chk.run_checks(p, strict=True)["exit_code"] == chk.EXIT_ERROR
    assert chk.run_checks(p)["exit_code"] == chk.EXIT_WARN


def test_placeholder_file_name_detected_without_flags(tmp_path):
    def mut(raw):
        entry_of(raw, "I_R")["file"] = "PLACEHOLDER_x.wav"
    p = make_real_set(tmp_path, mutate=mut)
    shutil.copy(os.path.join(str(tmp_path), "msg_I_R.wav"),
                os.path.join(str(tmp_path), "PLACEHOLDER_x.wav"))
    m = stim.load_manifest(p)
    assert m.is_placeholder("I_R") and not m.is_placeholder("I_L")
    assert m.is_placeholder(os.path.join(str(tmp_path), "PLACEHOLDER_x.wav"))


def test_word_end_not_before_end_of_file_is_error(tmp_path):
    p = make_real_set(tmp_path, mutate=lambda raw: entry_of(raw, "I_L").update(word_end_s=1.30))
    r = chk.run_checks(p)
    assert r["exit_code"] == chk.EXIT_ERROR
    assert any("I_L" in e and "word_end_s" in e for e in r["errors"])


def test_word_end_far_from_audible_end_warns(tmp_path):
    p = make_real_set(tmp_path, mutate=lambda raw: entry_of(raw, "A_R").update(word_end_s=1.0))
    r = chk.run_checks(p)
    assert r["exit_code"] == chk.EXIT_WARN
    assert any("A_R" in w and "audible end" in w for w in r["warnings"])
    r2 = chk.run_checks(p, word_end_tol=0.5)
    assert r2["exit_code"] == chk.EXIT_OK


def test_missing_file(tmp_path):
    p = make_real_set(tmp_path)
    os.remove(os.path.join(str(tmp_path), "msg_A_L.wav"))
    with pytest.raises(stim.ManifestError):
        stim.load_manifest(p)  # check_files=True: the robot refuses
    m = stim.load_manifest(p, check_files=False)
    assert m.stimuli["A_L"]["duration_s"] is None
    r = chk.run_checks(p)
    assert r["exit_code"] == chk.EXIT_ERROR
    assert any("A_L" in e and "not found" in e for e in r["errors"])
    assert chk.main(["--manifest", p, "--quiet"]) == 2


@pytest.mark.parametrize("kind", ["stereo", "rate", "8bit"])
def test_bad_wav_format_is_error(tmp_path, kind):
    p = make_real_set(tmp_path)
    f = os.path.join(str(tmp_path), "msg_I_R.wav")
    x = speech_like(1.35, 1.22, 554.0)
    if kind == "stereo":
        write_wav(f, x, channels=2)
    elif kind == "rate":
        write_wav(f, x[::2], rate=24000)
    else:
        write_wav(f, x, width=1)
    r = chk.run_checks(p)
    assert r["exit_code"] == chk.EXIT_ERROR
    assert any("msg_I_R.wav" in e for e in r["errors"]), r["errors"]


def test_44k_set_is_accepted_but_mixed_rates_warn(tmp_path):
    p = make_real_set(tmp_path, rate=44100)
    assert chk.run_checks(p, strict=True)["exit_code"] == chk.EXIT_OK
    write_wav(os.path.join(str(tmp_path), "sync_chime.wav"), gen.sync_chime(0.3, 48000), 48000)
    r = chk.run_checks(p)
    assert r["exit_code"] == chk.EXIT_WARN
    assert any("mixed sample rates" in w for w in r["warnings"])


def test_text_must_match_contract(tmp_path):
    p = make_real_set(tmp_path, mutate=lambda raw: entry_of(raw, "A_R").update(
        text="Please move left."))
    r = chk.run_checks(p)
    assert r["exit_code"] == chk.EXIT_ERROR
    assert any("A_R" in e and "contract text" in e for e in r["errors"])


def test_same_file_for_different_texts_is_error(tmp_path):
    p = make_real_set(tmp_path, mutate=lambda raw: entry_of(raw, "I_L").update(
        file="msg_I_R.wav"))
    r = chk.run_checks(p)
    assert any("used for different texts" in e for e in r["errors"])


def test_chime_to_message_shorter_than_chime_warns(tmp_path):
    def mut(raw):
        raw["chime_to_message_s"] = 0.3
        for e in raw["stimuli"]:
            e["chime_to_message_s"] = 0.3
    p = make_real_set(tmp_path, mutate=mut)
    r = chk.run_checks(p)
    assert r["exit_code"] == chk.EXIT_WARN
    assert sum("overlap" in w for w in r["warnings"]) == 6


def test_chime_timing_must_be_identical_for_all_stimuli(tmp_path):
    p = make_real_set(tmp_path, mutate=lambda raw: entry_of(raw, "P_L").update(
        chime_to_message_s=0.7))
    r = chk.run_checks(p)
    assert r["exit_code"] == chk.EXIT_ERROR
    assert any("chime_to_message_s differs" in e for e in r["errors"])


def test_different_chime_file_is_error(tmp_path):
    def mut(raw):
        entry_of(raw, "A_L")["chime_file"] = "chime2.wav"
    p = make_real_set(tmp_path, mutate=mut)
    write_wav(os.path.join(str(tmp_path), "chime2.wav"), gen.chime(0.4, 48000))
    r = chk.run_checks(p)
    assert any("different chime files" in e for e in r["errors"])


def test_loudness_spread_warns(tmp_path):
    # 0.5 -> 0.42 amplitude = -1.5 dB
    p = make_real_set(tmp_path, levels={"msg_A_R.wav": 0.42})
    r = chk.run_checks(p)
    assert r["exit_code"] == chk.EXIT_WARN
    assert r["loudness_spread_db"] == pytest.approx(1.51, abs=0.05)
    assert any("loudness spread" in w and "msg_A_R.wav" in w for w in r["warnings"])
    assert chk.run_checks(p, max_spread_db=2.0)["exit_code"] == chk.EXIT_OK
    # 0.5 -> 0.47 = -0.54 dB: within 1 dB
    p2 = make_real_set(_sub(tmp_path, "b"), levels={"msg_A_R.wav": 0.47})
    assert chk.run_checks(p2)["exit_code"] == chk.EXIT_OK


def _sub(tmp_path, name):
    d = os.path.join(str(tmp_path), name)
    os.makedirs(d)
    return d


def test_clipping_and_quiet_and_leading_silence_warn(tmp_path):
    p = make_real_set(tmp_path)
    d = str(tmp_path)
    write_wav(os.path.join(d, "msg_I_R.wav"), np.clip(speech_like(1.35, 1.22, 554.0, 2.0), -1, 1))
    write_wav(os.path.join(d, "msg_P.wav"), speech_like(1.40, 1.25, 440.0, lead=0.3))
    r = chk.run_checks(p, max_spread_db=100.0)
    txt = " | ".join(r["warnings"])
    assert "clipped samples" in txt
    assert "P_R: sound starts 0.300" in txt
    p2 = make_real_set(_sub(tmp_path, "q"), levels=dict((v[0], 0.05) for v in REAL_TIMES.values()))
    txt2 = " | ".join(chk.run_checks(p2)["warnings"])
    assert "very low" in txt2


def test_silent_file_is_error(tmp_path):
    p = make_real_set(tmp_path)
    write_wav(os.path.join(str(tmp_path), "msg_A_L.wav"), np.zeros(int(1.6 * 48000)))
    r = chk.run_checks(p)
    assert any("A_L: file is silent" in e for e in r["errors"])


# ------------------------------------------------------------------- structural validation

@pytest.mark.parametrize("mutate, msg", [
    (lambda raw: raw["stimuli"].pop(), "missing stimulus ids"),
    (lambda raw: raw["stimuli"].append(dict(raw["stimuli"][0])), "duplicate"),
    (lambda raw: entry_of(raw, "I_R").update(side="L"), "does not match"),
    (lambda raw: entry_of(raw, "I_R").update(message="X"), "message must be"),
    (lambda raw: entry_of(raw, "I_R").update(id="I_X"), "unknown id"),
    (lambda raw: entry_of(raw, "I_R").update(word_end_s="soon"), "must be a number"),
    (lambda raw: entry_of(raw, "I_R").update(word_end_s=0), "word_end_s must be > 0"),
    (lambda raw: entry_of(raw, "I_R").update(chime_to_message_s=-0.1), ">= 0"),
    (lambda raw: entry_of(raw, "I_R").pop("text"), "missing text"),
    (lambda raw: entry_of(raw, "I_R").update(word_end_status="guess"), "word_end_status"),
    (lambda raw: entry_of(raw, "I_R").update(placeholder="no"), "true or false"),
    (lambda raw: raw.update(stimuli={}), "non-empty list"),
])
def test_structural_errors_raise(tmp_path, mutate, msg):
    p = make_real_set(tmp_path, mutate=mutate)
    with pytest.raises(stim.ManifestError) as ei:
        stim.load_manifest(p, check_files=False)
    assert msg in str(ei.value)
    r = chk.run_checks(p)
    assert r["exit_code"] == chk.EXIT_ERROR


def test_top_level_defaults_fill_entries(tmp_path):
    def mut(raw):
        for e in raw["stimuli"]:
            del e["chime_file"]
            del e["chime_to_message_s"]
    p = make_real_set(tmp_path, mutate=mut)
    m = stim.load_manifest(p)
    for e in m.stimuli.values():
        assert e["chime_to_message_s"] == 0.6
        assert os.path.basename(e["chime_file"]) == "chime.wav"


def test_missing_manifest_and_bad_yaml(tmp_path):
    with pytest.raises(stim.ManifestError):
        stim.load_manifest(os.path.join(str(tmp_path), "nope.yaml"))
    bad = os.path.join(str(tmp_path), "bad.yaml")
    with open(bad, "w") as f:
        f.write("stimuli: [unclosed\n")
    with pytest.raises(stim.ManifestError):
        stim.load_manifest(bad)
    assert chk.run_checks(bad)["exit_code"] == chk.EXIT_ERROR


# ------------------------------------------------------------------------------ hash, levels

def test_hash_is_location_independent_and_content_sensitive(tmp_path):
    a = _sub(tmp_path, "a")
    pa = make_real_set(a)
    b = os.path.join(str(tmp_path), "elsewhere", "b")
    shutil.copytree(a, b)
    ha = stim.load_manifest(pa).hash()
    hb = stim.load_manifest(os.path.join(b, "manifest.yaml")).hash()
    assert ha == hb and len(ha) == 64
    write_wav(os.path.join(b, "msg_I_R.wav"), speech_like(1.35, 1.22, 555.0))
    assert stim.load_manifest(os.path.join(b, "manifest.yaml")).hash() != ha


def test_analyse_samples_known_sine():
    rate = 48000
    t = np.arange(rate) / float(rate)
    x = 0.5 * np.sin(2 * np.pi * 1000.0 * t)
    a = chk.analyse_samples(x, rate)
    assert a["peak_dbfs"] == pytest.approx(20 * math.log10(0.5), abs=0.01)
    assert a["rms_dbfs"] == pytest.approx(20 * math.log10(0.5 / math.sqrt(2)), abs=0.01)
    assert a["active_rms_dbfs"] == pytest.approx(a["rms_dbfs"], abs=0.01)
    assert a["sound_onset_s"] == 0.0 and a["sound_end_s"] == pytest.approx(1.0)
    assert a["n_clipped"] == 0
    z = chk.analyse_samples(np.zeros(100), rate)
    assert z["sound_end_s"] is None


def test_to_dict_and_lookup():
    m = stim.load_manifest()
    assert m.entry("I", "R") is m["I_R"] and "A_L" in m and len(m) == 6
    d = m.to_dict()
    assert set(d["stimuli"]) == set(conventions.STIMULUS_IDS)
    assert d["sync_chime_file"] == m.sync_chime_file


# ---------------------------------------------------------------- robot runtime compatibility

@pytest.mark.parametrize("rel", ["src/hearing_pass/stimuli.py", "scripts/stimuli_check.py",
                                 "scripts/make_placeholder_stimuli.py"])
def test_python38_compatible_source(rel):
    path = os.path.join(REPO, rel)
    with open(path, "rb") as f:
        raw = f.read()
    assert b"\r\n" not in raw, "CRLF line endings"
    src = raw.decode("utf-8")
    ast.parse(src, feature_version=(3, 8))
    for bad in ("removeprefix", "removesuffix", "default_rng", " | None"):
        assert bad not in src, bad
    assert not re.search(r"^\s*match\s.*:\s*$", src, re.M)
    if rel.startswith("src/"):
        assert "import numpy" not in src and "rospy" not in src
