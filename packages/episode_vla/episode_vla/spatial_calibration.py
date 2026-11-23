"""Render physical ChArUco geometry and reuse the Episode1 calibration solver."""
import argparse
import json
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET
import cv2
import mujoco
import numpy as np
from scipy.spatial.transform import Rotation
from .simulation import Simulation

SIZE = (640, 480)
OPTICAL = np.diag([1., -1., -1.])


def pose(rotation, translation):
    value = np.eye(4)
    value[:3, :3], value[:3, 3] = rotation, translation
    return value


def capture(source, output, board_path):
    output.mkdir(parents=True, exist_ok=False)
    spec = json.loads(board_path.read_text())
    width, height = spec["squares_x"], spec["squares_y"]
    square = spec["nominal_square_m"]
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    board = cv2.aruco.CharucoBoard((width, height), square, spec["nominal_marker_m"], dictionary)
    board.setLegacyPattern(True)
    if not np.allclose(board.getChessboardCorners(), spec["corner_points_m"], atol=1e-7):
        raise ValueError("Marker-board geometry differs from the existing Episode1 board")
    if board.getIds().reshape(-1).tolist() != spec["marker_ids"]:
        raise ValueError("Marker IDs do not agree with the existing Episode1 board")
    detector = cv2.aruco.CharucoDetector(board)
    margin = 30
    image = board.generateImage((width*120+2*margin, height*120+2*margin), marginSize=margin)
    cv2.imwrite(str(output/"board.png"), image)
    border = square*margin/120
    x0, x1, y0, y1 = -border, width*square+border, -border, height*square+border
    mesh = [
        f"v {x0} {y0} 0", f"v {x1} {y0} 0", f"v {x1} {y1} 0", f"v {x0} {y1} 0",
        f"v {x0} {y0} .001", "vt 0 1", "vt 1 1", "vt 1 0", "vt 0 0",
        "f 1/1 3/3 2/2", "f 1/1 4/4 3/3",
    ]
    (output/"board.obj").write_text("\n".join(mesh)+"\n")
    scene = ET.parse(source)
    root = scene.getroot()
    asset = root.find("asset")
    ET.SubElement(asset, "texture", name="calib_texture", type="2d", file=str(output/"board.png"))
    ET.SubElement(asset, "material", name="calib_material", texture="calib_texture", emission=".45", specular="0")
    ET.SubElement(asset, "mesh", name="calib_mesh", file=str(output/"board.obj"), inertia="shell")
    binding = ET.SubElement(root.find("worldbody"), "body", name="calib_board", mocap="true", pos="0 0 1")
    ET.SubElement(binding, "geom", type="mesh", mesh="calib_mesh", material="calib_material",
                  contype="0", conaffinity="0", mass=".001")
    scene.write(output/"calib.xml")
    sim = Simulation(output/"calib.xml")
    renderer = mujoco.Renderer(sim.model, width=SIZE[0], height=SIZE[1])
    camera = sim.model.camera("front").id
    board_body = sim.model.body("calib_board").id
    mocap = sim.model.body_mocapid[board_body]
    camera_pose = pose(sim.data.cam_xmat[camera].reshape(3,3)@OPTICAL, sim.data.cam_xpos[camera])
    tcp = sim.tcp_id
    tcp_pose = lambda: pose(sim.data.site_xmat[tcp].reshape(3,3), sim.data.site_xpos[tcp])
    stamp = 0
    rng = np.random.default_rng(32041)
    center = np.array([width*square/2, height*square/2, 0.])

    def take(matrix, label, with_pose=False):
        nonlocal stamp
        sim.data.mocap_pos[mocap] = matrix[:3,3]
        quat = Rotation.from_matrix(matrix[:3,:3]).as_quat()
        sim.data.mocap_quat[mocap] = quat[[3,0,1,2]]
        mujoco.mj_forward(sim.model, sim.data)
        renderer.update_scene(sim.data, camera="front")
        rgb = renderer.render()
        corners, ids, _, _ = detector.detectBoard(cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY))
        stamp += 1
        if corners is None or len(corners) < 12 or cv2.contourArea(cv2.convexHull(corners)) < np.prod(SIZE)*.01:
            if label == "handeye" and stamp % 10 == 0:
                cv2.imwrite(str(output/f"rejected_{stamp:04d}.png"), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
            return None
        image_path = output/f"{label}_{stamp:04d}.png"
        cv2.imwrite(str(image_path), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
        row = {"schema": "episode_board_observation_v1", "board_id": spec["board_id"],
               "width": SIZE[0], "height": SIZE[1], "frame_id": "front_optical",
               "measured_square_m": square, "stamp_sec": stamp, "stamp_nanosec": 0,
               "image": image_path.name, "_source": image_path.name,
               "corners": [{"id": int(i), "u": float(p[0]), "v": float(p[1])}
                           for i,p in zip(ids.ravel(), corners.reshape(-1,2))]}
        if with_pose:
            row["T_base_tool"] = tcp_pose().tolist()
            # Camera and SDK readback share the capture state. The window describes
            # this simulated stationary acquisition, not a real hardware clock.
            row["capture_sim_s"] = float(sim.data.time)
        return row

    intr = {"training": [], "validation": []}
    eye = {"training": [], "validation": []}
    try:
        for j in range(180):
            role = "training" if len(intr["training"]) < 32 else "validation"
            rotation = Rotation.from_euler("xyz",rng.uniform([-.51,-.55,-.6],[.51,.55,.6])).as_matrix()
            projected = rng.uniform([-.19,-.14,.48],[.19,.14,.86])
            row = take(camera_pose @ pose(rotation, projected-rotation@center), "intrinsics")
            if row is not None:
                intr[role].append(row)
            if len(intr["validation"]) == 8:
                break
        mount_rotation = tcp_pose()[:3,:3].T@camera_pose[:3,:3]
        # A rigid stand-off places the board on the camera-facing side of the wrist.
        offset = tcp_pose()[:3,:3].T @ (camera_pose[:3,:3] @ np.array([0.,0.,-.28]))
        mount = pose(mount_rotation, offset-mount_rotation@center)
        nominal_rotation = tcp_pose()[:3,:3].copy()
        def readback():
            stamp_ns = round(sim.data.time*1e9)
            return {"request_start_ns":stamp_ns-500_000,"request_end_ns":stamp_ns+500_000,
                    "convention_verified":True,"T_base_tool":tcp_pose().tolist()}
        for j in range(150):
            xyz = rng.uniform([.19,-.055,.13],[.28,.055,.22])
            rotate = Rotation.from_euler("xyz", rng.uniform(-.36,.36,3)).as_matrix()
            try:
                goal = sim.ik(xyz, rotate@nominal_rotation)
            except ValueError:
                continue
            action = np.r_[goal, 1.]
            for _ in range(65):
                sim.step(action)
            before = []
            for k in range(12):
                sim.step(action)
                if k % 2 == 0:
                    before.append(readback())
            role = "training" if len(eye["training"]) < 22 else "validation"
            row = take(tcp_pose()@mount, "handeye", True)
            sim.step(action)
            if row is not None:
                row["pose_reads"] = [*before,readback()]
                eye[role].append(row)
            if len(eye["validation"]) == 7:
                break
    finally:
        renderer.close()
        sim.close()
    (output/"samples.json").write_text(json.dumps({"intrinsics":intr,"handeye":eye}, indent=2))
    (output/"truth_for_evaluation.json").write_text(json.dumps(
        {"T_base_camera":camera_pose.tolist(),"T_tool_board":mount.tolist()},indent=2))
    print({k:[len(v["training"]),len(v["validation"])] for k,v in (("intrinsics",intr),("handeye",eye))}, flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("scene",type=Path)
    p.add_argument("output",type=Path)
    p.add_argument("--vision",type=Path,required=True)
    a = p.parse_args()
    a.output = a.output.resolve()
    board = a.vision.resolve()/"config/charuco_a4.json"
    capture(a.scene.resolve(),a.output,board)
    subprocess.run(["/usr/bin/python3", str(Path(__file__).with_name("spatial_calibration_solve.py")),
                    str(a.vision.resolve()/"scripts"),str(board),str(a.output)], check=True)


if __name__ == "__main__":
    main()
