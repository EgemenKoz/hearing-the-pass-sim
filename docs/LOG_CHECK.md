# Checking the robot log after a walk

`scripts/check_session_log.py` reads one participant's session folder and says whether the
message, the side the robot passed on and the route are logged for every planned walk.
It only reads files and does not need ROS.

**Status.** It was written after the pilot of 14 December 2026. It was tested only with
synthetic logs. It was not used on 14 December and has not been tried on the robot.

## How to run it

```
python scripts/check_session_log.py data/P003 --plan pilot5
```

`--plan` says which walks should be there:

- `pilot5`: the five-walk plan of the pilot (one P, I left and right, A left and right);
- `schedule`: the robot walks of the `schedule_P###.csv` in the session folder;
- a list such as `P,I_L,A_R` (`P` without a side accepts either side).

`P`, `I` and `A` are the presence, intent and action messages. `L` and `R` say on which side of
the participant the robot passes.

Run it after every walk. The walks still to come are listed as missing until they are done.
Exit code: 0 complete, 1 something is missing or inconsistent, 2 the input cannot be read.

## What it needs

The session folder written by `scripts/run_session.py`: `events.csv`, `responses.csv` and one
`trial_##.csv` per walk (written by the pass controller). `events.csv` and `responses.csv` are
written only by `run_session.py`. A walk started without it (for example only from
`operator_console.py`) cannot be checked.

## What it checks per walk

- Message and side are filled in, and `responses.csv` and the `trial_start` event agree.
- The `message_onset` event names the same stimulus, there is no `audio_error`, the audio mode
  is not `log` and no placeholder sound was used.
- The logged text fits the side: an intent message names the robot's side and an action message
  names the opposite side (texts of `docs/INTERFACES.md` section 1).
- The `shift_start` event and the robot positions in `trial_##.csv` show the same side.
- `pass_complete` is logged and the outcome is `completed`.

A planned walk counts only if one attempt has no problem and is marked valid. Catch walks
(walks where the robot does not move) are listed but not checked.

## What it cannot tell

- Whether the participant could hear the sound. The log shows that the player was started.
- Whether the walk was filmed. The log has no field for the camera, so check that by hand.
- The route comes from the robot's own position estimate, not from an outside measurement.
