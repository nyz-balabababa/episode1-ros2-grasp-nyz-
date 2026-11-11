# Third-party provenance

This package implements its own Episode1 simulator, observation protocol, asynchronous
controller, ROS adapter and dataset workflow. No vendor TCP motion code is executed.

| Source | Use | License / boundary |
|---|---|---|
| https://github.com/joykraft/vla_pi0 | Architecture reference: remote policy, two views, asynchronous action chunks | Referenced `lerobot/` tree carries Apache-2.0; source files were inspected, not copied into this package |
| https://github.com/huggingface/lerobot/tree/v0.4.4 | Installed dependency; actual SmolVLA implementation | Apache-2.0 |
| https://huggingface.co/lerobot/smolvla_base | Base checkpoint for fine-tuning | Follow the upstream model card/license |
| https://huggingface.co/HuggingFaceTB/SmolVLM2-500M-Video-Instruct | SmolVLA backbone configuration/tokenizer | Follow the upstream model card/license |
| https://github.com/Physical-Intelligence/openpi | Optional upstream WebSocket policy client | Apache-2.0; install independently when using OpenPI |
| https://enpeicv.com/files/ros2/student_ros.zip | Manufacturer Episode1 URDF and STL | No explicit redistribution license found; downloaded separately, not committed |
| https://github.com/google-deepmind/mujoco | Physics and rendering runtime | Apache-2.0 |

Downloaded base checkpoint revision: `5e8d12a6e2975b0e5e5fce7c8caf47c371d257b6`.
Its `model.safetensors` SHA256 was verified against the official Hugging Face LFS record:
`7cd549ac2351fb069c0ddb3c34ad2d09cfc92b56a15dccdfc2e41467aaca01eb`.

Downloaded SmolVLM configuration/tokenizer revision:
`7b375e1b73b11138ff12fe22c8f2822d8fe03467`.
SmolVLA already includes the backbone weights, so loading does not download a second
backbone weight file. `EPISODE_VLA_VLM_PATH` can point at a local configuration/tokenizer
directory for offline operation.

The manufacturer import records archive, original URDF and mesh SHA256 values in
`vla_assets/provenance.json`. Gripper geometry, gains, effort caps, friction and camera
extrinsics are simulation assumptions. They are not measurements of the user's hardware.
