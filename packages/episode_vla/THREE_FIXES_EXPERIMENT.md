# Sequential execution and targeted-data experiment

Experiment root: `/home/nayra/ros2_ws/vla_runs/three_fixes_20261117`.

This experiment uses the Python ContinuousController / real SmolVLA WebSocket
pipeline. It is not a C++ ROS deployment or hardware validation. Default
controller admission remains `legacy`; candidate behavior is opt-in.

## Step 1: timing_v2

- Preserve acquisition-time timestamps and the 250 ms observation deadline.
- Request the next image relative to the preceding acquisition time, including at
  startup. Retry aged startup images before accepting the task (bounded retries).
- Hold a bounded trace buffer in memory and serialize/flush after the control loop.
- Record render queue/render duration, loop delay, controller/physics duration,
  sleep overshoot, and explicit deadline-fault events.

## Step 2: handoff_mode=pick_hold

All phase, age, direction and joint join limits remain. New admissions are:
- Replay a previously unexecuted gripper prefix from a nearby joint state instead
  of skipping it; joint/command differences are bounded to 0.08 rad.
- For a nearby closing transition, align the arm first with the existing gripper
  command, then close; the alignment bridge has a 0.5 s bound.
- Only for a pick-and-hold task, when six consecutive measurements show a closed
  command and a larger measured aperture, maintain closing effort if the entire
  proposed chunk is below the explicit-open threshold and ends in closure.
  This gap is NOT called verified object contact. Explicit reopening is not
  silently clamped. This heuristic may preserve a bad pinch and must be evaluated.

Every admission includes a reason and relevant checks in diagnostics.

## Step 3: targeted data

Capture real policy deviations on existing TRAIN layouts only. Restore complete
MuJoCo integration states. The privileged IK teacher opens, retreats, realigns,
descends, closes, settles and lifts. Only physically successful episodes enter
training. No evaluation-time expert fallback or point cloud.

Train two matched 600-step branches from the same original checkpoint: old data
versus old plus targeted corrections. Same optimizer settings and initial seed;
sampling streams differ with datasets. Preserve original normalization and
validation episodes.

## Validation

Five arms on 12 new layouts × two instructions, 14 s each. A frozen copy preserves
the original execution implementation. Trial order and per-connection model
seeds are shared; asynchronous timing is not bit deterministic. A fixed mixed arm
order reduces a simple warm-up trend, but a single run cannot exclude host-load
effects. Keep all faults in the primary success denominator. Treat layout pairs
as clustered observations; do not claim training-seed robustness from one seed.

See experiment `plan.json`, `pipeline.sh`, raw traces and eventual summary.
