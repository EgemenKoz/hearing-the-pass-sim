# Hearing the Pass – video analysis of the pilot walks

> **Data note:** this public copy contains only the code, the report and summary figures. Videos, per-walk trajectories, measurements and condition labels (`data/`, `results/`) are kept in the team's private repository because the participants' consent for public sharing is not confirmed.

Pose-based analysis of the pilot video recordings for the HRI project
*Hearing the Pass: Intent Statements versus Action Instructions during Rear Robot Overtaking*.

The question: when a robot overtakes a walking person from behind, which message
makes people step aside in the right direction?

| Code | Robot says | Meaning |
|---|---|---|
| **P** | “Arkanızdan yaklaşıyorum.” | presence only, no side |
| **I-R / I-L** | “Sağınızdan / Solunuzdan geçiyorum (yaklaşıyorum).” | robot states **its own** passing side |
| **A-R / A-L** | “Sağınıza / Solunuza geçin lütfen.” | robot tells the **person** where to move |

Each participant did up to 5 walks (one per message) while reading a card task.
A phone camera at the end of the corridor filmed them walking toward it.

**→ Results: see [`REPORT.md`](REPORT.md).**

## Pipeline

```
data/video_ids.csv ──gdown──► data/videos/*.MOV   (29 walks, IMG_4468–IMG_4496; first 5 recordings skipped)
                                   │
   src/calibrate.py   floor calibration from the 33 cm tile grid (vanishing point + tile width)
   src/pose_extract.py  YOLO11x-pose + ByteTrack → results/pose/*.npz
   src/classify_audio.py  Whisper large-v3 forced-choice → message type (P / I / A)
   src/audio_refine.py    sliding-window Whisper scoring → message onset + right/left
   data/annotations.csv   final condition + robot passing side per walk (audio + visual check)
   src/trajectories.py  ankle midpoint → floor-plane lateral position (cm)
   src/analyze.py       metrics, tests, figures → results/, figures/
```

### Floor calibration (cm from pixels)
The camera is fixed and has almost no roll, so each image row is a line of constant depth.
Longitudinal grout lines are detected (LSD + RANSAC) and give the corridor vanishing point
`(x_vp, y_h)`. The 33 cm tile width measured near the bottom of the image gives the camera
height `Hc`; the spacing of transverse grout lines gives the focal length `f`. Then for a floor point

```
lateral X = (x − x_vp)·(Hc − h)/(y − y_h)      depth Z = f·(Hc − h)/(y − y_h)
```

with `h` = 8 cm for ankle keypoints. The calibration is very stable across all 29 videos:
`Hc` = 126–130 cm and `f` ≈ 1630–1700 px (`results/calibration.json`, overlays in `results/calib/`).

### Participant position
YOLO11x-pose with ByteTrack. The participant is the longest track. The foot point is the mean of
the two ankle keypoints (confidence ≥ 0.5). Outliers more than 25 cm from a rolling median are dropped,
then the signal is resampled to 30 Hz and smoothed with a Savitzky–Golay filter (0.5 s).

### Which message was played?
The robot's voice is faint in the phone audio, so free transcription hallucinates.
Instead each candidate phrase is **scored** with Whisper large-v3 (teacher forcing):
`S = log p(phrase | audio) − log p(phrase | silence)`. The highest score wins.
A sliding 2.5 s window then locates the message in time (message onset) and re-scores right vs left
with four different audio filters.

### Metrics (per walk)
`lat0` = mean lateral position in the 1 s before message onset. `e` = expected direction
(I-R → left, I-L → right, A-R → right, A-L → left, P → away from where the robot actually passed).

* `D(t) = e·(lat(t) − lat0)`: **positive = moved the expected/safe way, negative = wrong way**
* `D_T`: D at 1.5 s after onset (the proposal's primary endpoint)
* `D_peak`: signed D at the largest lateral excursion after onset (the "lateral escape")
* `first_dir`: direction of the first excursion ≥ 10 cm that is sustained for 0.2 s (expected / wrong / none)
* `latency`: time from message onset to that excursion
* `correction`: first move was the wrong way, then it reversed past +10 cm
* `speed_change`: forward walking speed 0–2 s after onset minus the 1 s before

## Reproduce

```powershell
pip install ultralytics opencv-python numpy pandas scipy matplotlib gdown
# videos (needs access to the Drive folder)
# then:
python src/pose_extract.py data/videos results/pose
python -c "import sys,json,glob,os; sys.path.insert(0,'src'); from calibrate import calibrate; json.dump({os.path.basename(v)[:-4]: calibrate(v) for v in sorted(glob.glob('data/videos/*.MOV'))}, open('results/calibration.json','w'), indent=1)"
# audio: separate venv with openai-whisper (GPU, ~3 GB VRAM in fp16)
python src/classify_audio.py data/videos results/audio_conditions.json large-v3
python src/audio_refine.py data/videos results/audio_conditions.json results/audio_refined.json
python src/analyze.py
```

Raw videos and model weights are not in the repository: the videos are identifiable participant data.
