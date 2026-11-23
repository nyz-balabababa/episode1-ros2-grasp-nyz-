# RGB VLA target-approach audit

This experiment diagnoses instruction-conditioned action prediction, joint tracking,
and closure timing before adding point-cloud feedback. Run artifacts are under
/home/nayra/ros2_ws/vla_runs/localization_20261116.

## Evidence and interpretation

- FK of selected joint commands is compared with measured TCP and target truth.
  Target truth is used by offline scoring only; no point cloud or object coordinates
  are fed to the policy or used to correct an action.
- Paired validation first frames are byte-identical. Only the red/blue token differs.
  Same random seeds are used across each prompt pair.
- First predicted chunk endpoint tests and teacher-state prediction errors are
  diagnostic metrics, not physical grasp success rates.
- The 35 mm first-closure classifier is a coarse TCP-distance metric; it does not
  represent an object detector or the actual finger capture region.
- The runner remains the Python ContinuousController/WebSocket experiment harness.
  The C++ ROS launch and actual robot SDK have not been changed.

## Candidate training change

The new paired-start-fraction .6 option mixes paired early approach frames with
uniform samples from the whole demonstration. Half of paired samples use frame
zero, ensuring identical images/state and opposing goals that require instruction
use. The other half use the first 16 frames. Labels are original recorded commands,
with original normalization. Sampling uses only the training split.
Defaults are unchanged.

The candidate also continues training for 1400 optimizer steps at 1e-4. Any gain
is therefore from the entire training recipe; it does not isolate sampling from
extra optimization or learning-rate effects.

## Tools

- localization_audit.py: FK of logged selected commands; teacher-state predictions;
  four-seed initial prompt pairs; optional --trace-dir for an individual rollout.
- spatial_rollout.py --diagnostics: saves every raw returned action chunk plus
  applied command, actual state, chunk phase and observation timestamps.
- train.py --paired-start-fraction .6 --paired-start-frames 16: opt-in training recipe.

Validation layouts select the checkpoint. The original test layouts are
diagnostically reused and explicitly labelled. A further set of six layouts was
frozen before candidate evaluation; its hash is in evaluation_plan.json.


## Visual-language candidate

The paired-only candidate increased initial prompt response but degraded later
teacher-state prediction and was not selected. A second candidate starts again
from the original spatial checkpoint. It uses a fixed normalized front-camera
workspace ROI, 40% paired-start sampling and updates text-fusion layers 8 through
13 alongside the existing action expert. The first run was interrupted after 200 logged steps without a checkpoint. The completed-retry target is 800 steps at 5e-5 from the original checkpoint. Vision encoder
weights remain frozen.

The ROI is a fixed camera setup property, not a detected/ground-truth object crop.
Full original images remain in the dataset and transport. Processor performs the
same Pillow crop/resize for training and inference, with the ROI serialized in
episode_vla.json. The wrist image remains full-frame. Camera calibration/depth are
not changed and point clouds are not used in these experiments.

The combined candidate cannot attribute gains separately to crop, fusion-layer
training or sampling; this is an engineering improvement experiment, not a
single-variable architecture ablation.
