# Five-way spatial/language diagnostic

Artifacts: /home/nayra/ros2_ws/vla_runs/five_way_20261116

1. Single-object: reset the same arm and target, relocate the other free body outside the camera/workspace. Keep policy inputs RGB/state/text. The single-object image is a distribution change from two-object fine-tuning; poor results alone do not establish absence of localization.
2. Dual/counterfactual: same physical layout and arm state, red versus blue prompt; then swap red/blue positions. Same four random seeds per first-chunk probe. Same-image hash assertions verify prompt pairs.
3. Tiny-fit: only frame zero from two training layouts/four original expert trajectories; 600 optimizer steps; 6 VLM fusion layers and the action expert are trainable. Original separate validation episodes remain excluded from training. The checkpoint tests initial mapping capacity, not complete grasp behavior.
4. Curriculum candidate: start from tiny-fit; restore all 36 original training episodes, 50% paired-start batches and 50% uniform full-trajectory batches; 600 steps at 3e-5. Evaluate both initial mapping and the unchanged production-style Python ContinuousController on two validation layouts.
5. Correction feasibility: save complete MuJoCo integration states on actual baseline dual-object rollouts, only in training layouts, after 3 seconds when target XY error exceeds 35 mm. Restore using the existing corrections.restore routine, then use the existing privileged expert. Object truth is permitted for scoring and expert labels only. Correction success is not policy success. These corrections are saved separately and not mixed into curriculum training.

The 24 baseline diagnostic rollouts execute 25 actions per inference chunk for at
most 10 simulated seconds, with physics paused while inference runs. This isolates
policy behavior from network/compute latency. Their success rates cannot be
directly compared with the realtime 14-second ROS/WebSocket-style runner.
All four layouts in this diagnostic use zero support height. There are two training
and two validation layouts; seed repetitions are not independent new scenes.

No point cloud, real robot SDK, default launch checkpoint or C++ controller is
changed. The diagnostic script reuses existing policy adapter, physics, expert,
FK and snapshot restoration. Output command and joint conventions remain intact.
