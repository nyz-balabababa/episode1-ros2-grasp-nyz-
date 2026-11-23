"""Fit the virtual camera through the same offline ChArUco stages as hardware."""
import json
import sys
from pathlib import Path
import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation


def refine_reprojection(intrinsic, observations, seed):
    """Jointly refine the two fixed poses using OpenCV pixel projections."""
    camera = np.asarray(intrinsic["camera_matrix"])
    distortion = np.asarray(intrinsic["distortion"])

    def encode(t):
        value = np.asarray(t)
        return np.r_[Rotation.from_matrix(value[:3,:3]).as_rotvec(),value[:3,3]]

    def decode(p):
        t = np.eye(4)
        t[:3,:3],t[:3,3] = Rotation.from_rotvec(p[:3]).as_matrix(),p[3:]
        return t

    def residual(p, sample):
        pose, xyz, pixels = sample
        camera_board = np.linalg.inv(decode(p[:6])) @ pose @ decode(p[6:])
        predicted, _ = cv2.projectPoints(xyz,Rotation.from_matrix(camera_board[:3,:3]).as_rotvec(),
                                         camera_board[:3,3],camera,distortion)
        return predicted.reshape(-1,2)-pixels

    p0 = np.r_[encode(seed["T_base_camera"]),encode(seed["T_tool_board"])]
    fit = least_squares(lambda p:np.concatenate([residual(p,r).ravel() for r in observations["training"]]),
                        p0, loss="soft_l1", f_scale=.5, max_nfev=100)
    if not fit.success:
        raise ValueError("Hand-eye reprojection refinement did not converge")
    errors = {role:[float(np.sqrt(np.mean(np.sum(residual(fit.x,row)**2,axis=1)))) for row in rows]
              for role,rows in observations.items()}
    if any(not np.isfinite(v) or v>1. for values in errors.values() for v in values):
        raise ValueError(f"Hand-eye independent reprojection outside 1px acceptance: {errors}")
    return decode(fit.x[:6]),decode(fit.x[6:]),errors


def solve(calibration_dir, board_file, root):
    sys.path.insert(0, str(calibration_dir))
    from calibration_tools import load_board, intrinsics, board_pose, eye_to_hand, observation_points
    from handeye_pairing import pair_observation

    board = load_board(board_file)
    samples = json.loads((root/"samples.json").read_text())
    flags = cv2.CALIB_ZERO_TANGENT_DIST | cv2.CALIB_FIX_K1 | cv2.CALIB_FIX_K2 | cv2.CALIB_FIX_K3
    intr = intrinsics(samples["intrinsics"],board,flags=flags)
    intr["lens_model"] = "ideal_pinhole_distortion_fixed_to_zero"
    (root/"intrinsics.json").write_text(json.dumps(intr,indent=2))
    groups = {role:[] for role in samples["handeye"]}
    observations = {role:[] for role in groups}
    for role, rows in samples["handeye"].items():
        for row in rows:
            try:
                transform = board_pose(row,board,intr)
                paired = pair_observation(round(row["capture_sim_s"]*1e9),row["pose_reads"])
                xyz,pixels = observation_points(row,board)
            except ValueError as error:
                print(f"Rejected {row['image']}: {error}")
                continue
            groups[role].append({**paired,"sample_id":row["image"],"T_camera_board":transform["T_camera_board"]})
            observations[role].append((np.asarray(paired["T_base_tool"]),xyz.astype(float),pixels))
    dataset = {**groups,"schema":"episode_eye_to_hand_v1","translation_unit":"m",
               "robot_pose_convention":"T_base_tool","board_pose_convention":"T_camera_board",
               "pose_source_verified":True,"board_id":board["board_id"],"camera_frame_id":"front_optical",
               "base_frame_id":"episode_base","tool_frame_id":"tcp","origin":"rendered_charuco_physics"}
    # Use the shared Shah/PnP solver as a seed. Individual planar poses can be
    # noisy; final acceptance is by the original image corners on held-out poses.
    seed = eye_to_hand(dataset,max_translation_m=.03,max_rotation_deg=12.)
    camera,board_pose_fit,errors = refine_reprojection(intr,observations,seed)
    result = {k:seed[k] for k in ("schema","translation_unit","board_id","camera_frame_id",
                                 "base_frame_id","tool_frame_id","training_poses","validation_poses","origin")}
    result.update(physical_validated=False, status="simulated_reprojection_validated",
                  method="OpenCV Shah initialization and joint board/camera reprojection refinement",
                  T_base_camera=camera.tolist(),T_tool_board=board_pose_fit.tolist(),
                  initial_pnp_residuals=seed["residuals"],reprojection_rmse_px=errors)
    (root/"paired_dataset.json").write_text(json.dumps(dataset,indent=2))
    (root/"extrinsics.json").write_text(json.dumps(result,indent=2))
    print("Calibration solved",len(groups["training"]),len(groups["validation"]),max(errors["validation"]))


if __name__ == "__main__":
    solve(Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3]))
