# Hearing the Pass – pilot video analysis

> **Data note:** this public copy contains only the code, the report and summary figures. Videos, per-walk trajectories, measurements and condition labels (`data/`, `results/`) are kept in the team's private repository because the participants' consent for public sharing is not confirmed.

*29 pilot walks (IMG_4468–IMG_4496), 6 participants (S1–S6), 14 Dec 2026. Descriptive pilot analysis; n = 6 cannot test the hypotheses.*

## Bottom line

1. **Directional messages move people more and faster than the presence message.**
   After **I** ("Sağınızdan/Solunuzdan geçiyorum") and **A** ("Sağınıza/Solunuza geçin lütfen"),
   responders take a sharp sidestep of about **50–70 cm (1.5–2 tiles)** within about 1.5 s.
   After **P** ("Arkanızdan yaklaşıyorum") the move is a slow drift of **15–40 cm**.
2. **I (robot states its own side) was the most reliable message in this pilot:**
   in 9 of 12 walks the first move was the right way (away from the robot). Mean peak escape was **+32 cm (~1 tile)**.
   A's raw mean is lower (+11 cm), but it is pulled down by S1's two A walks, where the robot's route
   contradicted or did not match the instruction (see *Data issues*). Without them, A gives **6 of 8
   the right way, 0 the wrong way**, with mean **+35 cm**, about the same as I.
3. The proposal's predicted **toward-the-named-side confusion for I** (people stepping *toward*
   "sağınızdan" = right) was **rare**: only 2 of 12 I walks went the wrong way, one small (S6, −13 cm) and one
   an artefact of an early pre-message move (S5).
4. **Responses start 2.2–2.7 s after message onset.** At 1.5 s (the proposal's D(T) endpoint)
   nobody has moved yet: D(1.5 s) ≈ 0 ± 8 cm in all conditions. **T must be about 3–4 s in the main study.**
5. **Individual differences dominate.** S1, S3 and S4 sidestep about 50–60 cm in almost every walk, while
   S2 and S6 barely leave their line (11–17 cm mean). Person matters more than message here.

None of the condition differences are statistically interpretable
(Friedman P/I/A on peak displacement: χ² = 1.0, p = 0.61; all Wilcoxon p ≥ 0.16; n = 6).

## Results

### Peak lateral escape after the message (cm, + = expected direction)

| | P (presence) | I (robot's side) | A (instruction) |
|---|---|---|---|
| walks | 6 | 12 | 11 |
| first move expected / wrong / none (≥10 cm) | 5 / 1 / 0 | **9 / 2 / 1** | 6 / 3 / 2 |
| mean peak D (cm) | +20 | **+32** | +11 |
| mean \|peak\| (cm) | 25 | 37 | 41 |
| same, excluding S1's A walks (deviation) | +20 (5/1/0) | +32 (9/2/1) | **+35 (6/0/2)** |
| peak measured from walk start | +27 | +37 | +14 |
| median latency to ≥10 cm move (s) | 2.7 | 2.4 | 2.2 |
| median speed change 0–2 s after msg (cm/s) | +3.7 | −7.4 | **−12.2** |

* 1 tile = 33 cm. A typical responder's step (50–60 cm) is about **1.5–2 tiles**.
* **A** produces the quickest reaction and the largest slow-down. That fits an instruction that demands an action.
* **P** produces no slow-down and gradual drift, which looks like general avoidance rather than a decision.

### Per participant (mean signed peak, cm)

| | P | I | A | mean \|peak\| |
|---|---|---|---|---|
| S1 (4468–72) | +18 | +52 | −72 ⚠ | 54 |
| S2 (4473–77) | −14 | +10 | +3 | 11 |
| S3 (4478–81) | +35 | +54 | +56 | 50 |
| S4 (4482–86) | +40 | +62 | +61 | 57 |
| S5 (4487–91) | +27 | +11 | +32 | 30 |
| S6 (4492–96) | +15 | +1 | +8 | 17 |

⚠ S1's A walks: the robot passed or stayed on the side the person was told to move to (see below).

In S1, S3 and S4 the order is **P < I ≈ A**. S2 and S6 hardly react to anything.

### Every walk

| video | part. | cond. | robot side | peak D (cm) | first move | latency (s) |
|---|---|---|---|---|---|---|
| 4468 | S1 | P | R | +18 | expected | 5.0 |
| 4469 | S1 | I-R | R | +50 | expected | 2.3 |
| 4470 | S1 | I-L | L | +55 | expected | 2.4 |
| 4471 | S1 | A-L | L ⚠ | −54 | wrong | 1.3 |
| 4472 | S1 | A-R | L→ ⚠ | −91 | wrong | 1.2 |
| 4473 | S2 | P | L | −14 | wrong | 2.7 |
| 4474 | S2 | I-R | R | +7 | none | – |
| 4475 | S2 | A-R | L | −9 | none | – |
| 4476 | S2 | I-L | L | +14 | expected | 6.8 |
| 4477 | S2 | A-L | R | +14 | expected | 5.1 |
| 4478 | S3 | I-L | L | +53 | expected | 2.2 |
| 4479 | S3 | I-R | R | +56 | expected | 1.8 |
| 4480 | S3 | P | R | +35 | expected | 2.6 |
| 4481 | S3 | A-R | L | +56 | expected | 2.3 |
| 4482 | S4 | P | L | +40 | expected | 3.2 |
| 4483 | S4 | A-R | L | +53 | expected | 2.2 |
| 4484 | S4 | I-R | R | +73 | expected | 1.7 |
| 4485 | S4 | A-L | R | +69 | expected | 1.6 |
| 4486 | S4 | I-L | L | +51 | expected | 2.7 |
| 4487 | S5 | P | L | +27 | expected | 0.8 |
| 4488 | S5 | A-R | L | +10 | none¹ | – |
| 4489 | S5 | I-R | R | +41 | expected | 2.5 |
| 4490 | S5 | A-L | R | +54 | expected | 2.2 |
| 4491 | S5 | I-L | L | −19 | wrong¹ | 0.2 |
| 4492 | S6 | I-L | L | +16 | expected | 2.4 |
| 4493 | S6 | A-L | ? | −12 | wrong | 2.8 |
| 4494 | S6 | A-R | L | +28 | expected | 1.3 |
| 4495 | S6 | P | L | +15 | expected | 1.6 |
| 4496 | S6 | I-R | R | −13 | wrong | 3.8 |

¹ The person had already moved 20–28 cm **the expected way before the message onset** (4487, 4488, 4491).
Measured from the start of the walk these are +30 to +49 cm in the expected direction. Either they heard the robot's motor,
or the estimated onset is a bit late.

Full metrics (`results/walk_metrics.csv`) and tests (`results/tests.csv`) are in the private repository.

### Figures
* [`figures/D_curves_by_type.png`](figures/D_curves_by_type.png): D(t) after message onset, one line per walk
* [`figures/trajectories_topview.png`](figures/trajectories_topview.png): top-view paths per participant on the 33 cm grid
* [`figures/peak_by_type.png`](figures/peak_by_type.png), [`figures/first_direction.png`](figures/first_direction.png)
* `figures/pose_example_IMG_4470.jpg`: pose and foot point example (local only; shows a face, so it is not in git)

## How the conditions were identified

The robot's voice is faint in the phone audio, so the message was identified by **forced choice with Whisper
large-v3**: each of the five phrases is scored as log p(phrase | audio) − log p(phrase | silence).

* **Message type (P / I / A)**: clear in 26/29 walks (margin ≥ 4 log units, usually 6–23). Weaker in 4472, 4481 and 4494 (1.5–3), and very weak in 4468 (0.6). Each participant came out
  with exactly 1 P, 2 I, 2 A, as the design requires. The exception is 4468 (weak score), which is P by elimination.
* **I side** (sağınızdan / solunuzdan): agrees with the robot's visible passing side in **12/12** walks.
* **A side** (sağınıza / solunuza) is acoustically harder. For S2 and S4 both A walks scored "left". I resolved them with the
  design (one A-R and one A-L per person) plus the robot's passing side (the robot passes opposite to the instructed side).
  This rule holds in every other A walk except S1's.

## Data issues and deviations

* **S1, A walks (4471, 4472).** Audio clearly says 4471 = "Solunuza geçin" and 4472 = "Sağınıza geçin" (4/4 filter settings agree).
  But the robot came on the **left** in 4471, the very side the person was asked to move to, and in 4472 it started
  right and drifted left without overtaking. S1 moved away from the robot each time, against the instruction. Either the robot
  route was wrong or the two recordings' messages are swapped. **Please check the session notes.**
  These two walks drive the A mean down; the sensitivity rows above exclude them.
* **4493**: the robot stays hidden behind the participant, so its passing side is unclear.
* **S3** has only 4 walks (no A-L recording).
* **Pre-message moves** in 4487/4488/4491 (S5) and 4472: the robot's motor is probably audible before the speech.
* The recordings IMG_4463–4467 were skipped as instructed.
* The participant IDs S1–S6 are in recording order. They probably match P1–P6 of the form analysis, but this was not verified.

## Measurement accuracy

* Calibration from the tile grid is stable across all videos: camera height 126–130 cm, focal length about 1660 px.
  The predicted 33 cm grid overlays the real grout lines (`results/calib/*.jpg`, not in git).
* Lateral jitter of the raw foot point in the 1 s before the message: median SD 1.3 cm (max 4.6 cm). The 10 cm response threshold is well above it.
* At 10 m from the camera one pixel ≈ 0.9 cm laterally, and ankle keypoint jitter is a few pixels. So single values are good to
  about ±5 cm; the 30–70 cm effects are well above this.

## Recommendations for the main study

1. **Move the primary endpoint to T ≈ 3.5–4 s** after the direction word (or use peak displacement).
   Nobody has moved by 1.5 s.
2. **Log the robot route and message per walk**, and check that the A routes are mirrored (S1).
3. **Record the robot audio directly** (line-out or a lapel mic on the robot), or log message timestamps on the robot.
   Phone audio is barely enough to identify the message.
4. Consider masking or measuring **motor noise**: some people moved before the message.
5. Expect large between-person variance: some people never sidestep. Plan the mixed model with random participant effects
   and enough people (S2 and S6-type non-responders will dilute condition means).
