# Hearing the Pass – Experiment Protocol (pilot and main study)

Version: 7 December 2026. Applies to the 6-person pilot and, once the pilot criteria are met, the main study (target 18, minimum 12).

## 1. What the experiment tests

A MOBOROBO overtakes a walking participant from behind in a corridor and speaks first. Three messages are compared:

| Code | Message | Robot passes on the right | Robot passes on the left |
|---|---|---|---|
| P (Presence) | no direction | "Approaching behind you." | "Approaching behind you." |
| I (Intent) | robot's own path | "Passing on your right." | "Passing on your left." |
| A (Action) | instruction to the person | "Please move to your left." | "Please move to your right." |

Each message is preceded by the same short, non-directional chime. Primary measure (B1): signed lateral displacement of the participant 1.5 s after the end of the direction word (positive = away from the robot's path). Primary test: Intent vs Action on B1.

## 2. Design

- Within-subjects. 30 walks per participant: 24 robot passes (3 messages × 2 sides × 4) + 6 walks without the robot (catch trials).
- 3 blocks of 10 walks (8 robot + 2 catch), short break between blocks.
- Order is generated per participant by `scripts/make_schedule.py` (seeded by participant ID): message × side counts are exact over the session; no message more than 2 times in a row; no side more than 3 times in a row.
- Attention task: the participant remembers a 4–5 digit code during each walk and reports it at the goal.
- The robot's motion is not an independent variable: the same pre-defined path, speed and lateral offset on every trial, mirrored for left/right. Only the message changes.

## 3. Feasibility constraint: walking speed (resolve before the pilot)

The robot's top speed is 1.5 m/s. The pass only works if the participant walks clearly slower than that. Kinematic estimate (robot starts at rest when the person is 3 m ahead, accelerates at 1.0 m/s², message at 2.0 m gap, pass complete when the robot centre is 1.1 m ahead of the person):

| Walking speed | Pass complete after | Person has walked | Message → pass complete |
|---|---|---|---|
| 0.8 m/s | 7.5 s | 6.0 m | 4.4 s |
| 1.0 m/s | 10.4 s | 10.4 m | 6.2 s |
| 1.2 m/s | 17.4 s | 20.9 m | 10.3 s |
| 1.3 m/s | 26.1 s | 33.9 m | 15.5 s |

Normal adult walking is often 1.2–1.4 m/s, so an unconstrained walk does not fit a 10–15 m corridor. Options (choose one before the pilot):

1. **Tray task (recommended):** the participant carries a tray with two plastic cups of water while remembering the code. This fits the hospital scenario and typically slows walking to roughly 0.8–1.0 m/s. Measure it in the pilot.
2. Ask for a "relaxed, unhurried" pace and measure it; exclude walks faster than the limit from the pass analysis.
3. Use a longer corridor (≥ 20 m), if available.

The sweep in `scripts/feasibility_sweep.py` (to be implemented, see IMPLEMENTATION_TASKS.md) gives exact numbers for the chosen corridor.

Lateral clearance in a 2.7 m corridor: the robot is 0.70 × 0.47 m. With the person on the centre line (radius ~0.25 m) and the robot centre at y = ±0.95 m, the gap between the robot and the person is ~0.47 m and between the robot and the wall ~0.17 m. Wider corridors give more margin.

## 4. Roles (three team members)

| Role | Who | Responsibilities |
|---|---|---|
| E1 – Experimenter | [name] | Consent, forms, instructions, digit codes, F2 answers, interview |
| E2 – Robot operator | [name] | Laptop, starts each trial, monitors logs, robot reset between trials |
| E3 – Safety operator | [name] | Holds the hardware emergency stop at all times, watches the corridor, can stop any trial |

E3 does nothing else during trials.

## 5. Equipment and setup

Checklist (complete before every session):

- [ ] Corridor (or outdoor strip) of the length chosen in §3, at least 2.7 m wide, closed to other traffic.
- [ ] Floor tape: start line, goal line, cross lines every 1 m along the corridor, and lateral ticks every 50 cm across it (for camera calibration).
- [ ] Tripod camera at the goal end, ~2 m high, looking back down the corridor, covering the whole walking area. Recording at ≥ 30 fps.
- [ ] Second camera from the side (optional, for head turns and startle coding).
- [ ] MOBOROBO charged; speaker mounted at the robot centre; volume set to [__] dB(A) at 2 m (measure once with a sound-level app and keep it fixed).
- [ ] Hardware emergency stop tested.
- [ ] Laptop: `run_session.py` ready, schedule for the participant generated, clock synchronised; audio files from `stimuli/manifest.yaml` checked with `stimuli_check.py`.
- [ ] Sync event: at the start of each block, E2 triggers the sync chime and E1 claps in front of the camera, so that video and logs can be aligned.
- [ ] Printed or tablet forms F1–F4, consent form, digit-code list, tray with cups.

Technical dry run (without participants, after any change to the robot or corridor): 10 passes per side with a team member walking. Check that the message triggers within ±0.2 s / ±15 cm of the target gap, that the path is repeatable (lateral spread of the robot path < 5 cm), and that the safety stop works.

## 6. Session procedure (~30–35 minutes)

| Step | Time | What happens |
|---|---|---|
| 1. Welcome and consent | 5 min | E1 explains the study in general terms (robot messages in a shared corridor), video recording, right to stop at any time. Consent form signed. |
| 2. F1 participant form | 2 min | Age, gender, handedness, habitual walking side, hearing/walking self-report, robot experience. |
| 3. Normal walking speed | 2 min | 3 walks start → goal without the robot, carrying the tray. E2 records the speed. If the mean is above the feasibility limit, E1 repeats the "relaxed pace" instruction once. |
| 4. Familiarisation | 1 min | The participant watches the robot drive along the corridor once from the side. No message is played (avoids a passive demonstration of the signals). |
| 5. Block 1 | ~6 min | 10 walks (see §7). |
| Break | 1 min | |
| 6. Block 2 | ~6 min | 10 walks. |
| Break | 1 min | |
| 7. Block 3 | ~6 min | 10 walks. |
| 8. F3 message ratings | 3 min | Each of the three message recordings is replayed; 5 items rated 1–7 per message; preference ranking. |
| 9. F4 interview | 5 min | Audio-recorded: how messages were interpreted (intention or instruction?), what they did and why, any unsafe moment, guess of the study's purpose. |
| 10. Debrief | 2 min | Full purpose, hypotheses, number of robot-free walks. Ask not to discuss the study with potential participants. |

Standard instruction (E1, before Block 1): "Please walk at a relaxed pace from the start line to the goal line, carrying the tray and keeping the code in mind. A robot may come from behind and pass you. React however feels natural. At the goal, tell me the code and answer two short questions."

## 7. Per-walk procedure

1. The participant stands at the start line facing the goal, tray in hand. The robot waits behind, out of sight, at its start position.
2. E1 shows the digit code for 3 s, then hides it.
3. The participant says "ready"; E2 starts the trial on the laptop (logging begins).
4. The participant starts walking. The robot starts automatically when the participant crosses the 1 m mark.
5. Robot trial: the chime and message play at the target gap; the robot follows the fixed pass path on the scheduled side and stops past the goal. Catch trial: the robot does not move.
6. At the goal the participant reports the code. E1 asks F2: comfort (1–7) and, after robot trials, "Which side did the robot pass you on?" (right / left / not sure). E1 enters the answers.
7. The participant walks back to the start along the wall; E2 returns the robot along the other wall.
8. E2 checks the trial log (person tracked, message triggered, no safety stop) and marks the trial valid or invalid with a note.

## 8. Stop and abort rules

The trial is stopped (robot halted, trial marked invalid) if any of these occurs: the person enters the protected zone around the robot; tracking is lost; the participant asks to stop or shows discomfort; an unexpected obstacle; the message does not trigger. Invalid robot trials are repeated at the end of the block if time allows (logged as repeats). The session ends at once if the participant wants to stop or a safety concern arises.

## 9. Data collected per walk

| File | Content |
|---|---|
| `data/P###/session.json` | participant ID, schedule seed, setting (corridor/outdoor), parameters, F1 answers |
| `data/P###/trial_##.csv` | time, robot pose, person position (tracker), robot speed, events |
| `data/P###/events.csv` | trial start, robot start, chime onset, message onset, direction-word end (t0), safety stops, trial end |
| `data/P###/responses.csv` | code correct, comfort, side answer, valid flag, notes |
| `video/P###_block#.mp4` | tripod and side camera |
| `audio/P###_interview.m4a` | F4 interview |

Participant IDs only; names and consent forms are stored separately.

## 10. After each session

- [ ] Copy data and video to the shared encrypted folder; check file counts (30 trial files).
- [ ] Run `analysis/compute_measures.py` on the session to check tracking loss and trigger timing.
- [ ] Note anything unusual in `data/P###/notes.md`.

## 11. Pilot (6 participants)

- 3 participants in the corridor, 3 outdoors (or both settings with the same people if time allows). Choose the setting by message intelligibility and tracking loss.
- Evaluate the pilot success criteria in the rubric: side answer ≥ 90 %, robot noticed before the chime ≤ 10 %, trigger timing ±0.2 s, tracking loss ≤ 10 %, zero contacts, inter-coder κ ≥ 0.70, session ≤ 35 min, code recall 60–95 %.
- Report means and 95 % CIs only; compute the main-study N from the pilot B1 variance.
