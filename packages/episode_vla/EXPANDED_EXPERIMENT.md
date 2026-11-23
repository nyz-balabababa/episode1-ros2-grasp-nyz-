# Expanded paired-layout and failure-correction experiment

Run: /home/nayra/ros2_ws/vla_runs/expanded_20261117
Prepared by episode_vla.expanded_experiment; commands in run.sh inside that run.

- Add 24 paired training layouts and 6 paired validation layouts, with front/back,
  diagonal and side-by-side arrangements and three support heights. Keep the 18
  original training layouts and 6 original validation layouts.
- Plain data: 84 train episodes, 24 validation episodes. Mixed data adds 4 existing
  real-model-deviation expert takeover episodes from old training layouts.
- Start from five_way_20261116/curriculum_train/checkpoint. Train 400 start-focused
  steps, then fork two matched 600-step full-trajectory training runs. Both update
  fusion layers 8 through 13 and the action expert, LR 3e-5, batch 2, accumulation 2.
- 40% of batches use paired early frames. In the mixed arm only, each frame in
  remaining batches has 25% probability of coming from correction data (15%
  expected overall correction sampling). Paired sampling excludes correction
  episodes while retaining correct global dataset offsets. Defaults are unchanged.
- Test the previous candidate, the plain arm, and the mixed arm on the same 12 new
  layouts / 24 instructions each, 14 s per trial, one server seed (42), original
  realtime Python ContinuousController/WebSocket runner. Model-specific server
  restarts isolate state. Asynchronous timing still differs.
- Primary outcome: requested object lifted over 75 mm relative to support with
  bilateral finger contact sustained for one second. All trials remain in the
  denominator, including timeouts, underruns and invalid policy outputs.
- Report wrong-object lift, empty-grasp flag, no closure and controller faults.
  These diagnostic flags may overlap; they are not a partition of failure causes.
- Test layouts were frozen before training. An initial validation/test seed
  collision was corrected to test layout seed 20264117 during collection, before
  training/evaluation; plan.json stores the final hash. expert_initial_design_control
  is retained only as history. expert_test_control and split_audit refer to the
  corrected independent test, whose 24 expert trials succeeded.
- No pointcloud, geometric action correction, hardware SDK action, or default
  C++ launch change. Test truth is used for grading, not policy observations.
- Four correction demonstrations provide a limited ablation of this sampling
  recipe, not evidence about all possible correction-data strategies. One training
  seed and 12 paired layouts do not support broad reliability claims.
