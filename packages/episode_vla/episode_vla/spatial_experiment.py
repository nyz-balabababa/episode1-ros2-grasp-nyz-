"""Paired-instruction Episode1 simulation. Reuses the existing physics/IK expert.

Paired trials motivated by zwaneiz/so101-vla-pickplace (Apache-2.0).
"""
import argparse
from copy import deepcopy
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import mujoco
import numpy as np
from .simulation import Simulation, expert_trajectory, SCHEMA, ACTION_NAMES

COLORS = {"red": "object", "blue": "blue_object"}
PROMPTS = {color: f"Pick up the {color} cube and hold it above the table." for color in COLORS}


def prepare_scene(source, destination):
    tree = ET.parse(source)
    world = tree.getroot().find("worldbody")
    blue = deepcopy(world.find("body[@name='object']"))
    blue.set("name", COLORS["blue"])
    blue.set("pos", ".24 .05 .015")
    blue.find("freejoint").set("name", "blue_object_free")
    geom = blue.find("geom")
    geom.set("name", "blue_object_geom")
    geom.set("rgba", ".10 .27 .90 1")
    world.append(blue)
    support = ET.SubElement(world, "body", name="support", pos=".24 0 -.020", mocap="true")
    ET.SubElement(support, "geom", name="support_geom", type="box", size=".075 .088 .010",
                  rgba=".45 .45 .45 1", friction="2 .02 .001")
    tree.write(destination, encoding="utf-8", xml_declaration=True)


def layouts(count, split, seed):
    rng = np.random.default_rng(seed)
    for index in range(count):
        left = [float(rng.uniform(.217, .265)), float(rng.uniform(-.059, -.035))]
        right = [float(rng.uniform(.217, .265)), float(rng.uniform(.035, .059))]
        yield {"group": f"{split}_{index:03d}", "split": split, "seed": seed + index,
               "xy": dict(zip(COLORS, (left, right) if index % 2 == 0 else (right, left))),
               "support_m": (.0, .012, .024)[(index // 2) % 3]}


class SpatialSimulation(Simulation):
    def __init__(self, scene, image_size=224):
        super().__init__(scene, image_size=image_size)
        self.ids = {color: self.model.body(name).id for color, name in COLORS.items()}
        self.geom_ids = {color: self.model.geom("object_geom" if color == "red" else "blue_object_geom").id
                         for color in COLORS}
        self.fingers = {self.model.geom(f"{side}_pad").id: f"{side}_pad" for side in ("left", "right")}
        self.support_mocap = self.model.body_mocapid[self.model.body("support").id]

    def setup(self, layout, color):
        # The fixture is reset before capture, just as an operator places the objects.
        self.object_id = self.ids["red"]
        super().reset(layout["seed"])
        height = layout["support_m"]
        self.data.mocap_pos[self.support_mocap] = [.24, 0., height - .01 if height else -.02]
        for name, body in self.ids.items():
            adr = self.model.jnt_qposadr[self.model.body_jntadr[body]]
            self.data.qpos[adr:adr+7] = [*layout["xy"][name], .015 + height, 1., 0., 0., 0.]
        mujoco.mj_forward(self.model, self.data)
        self.object_id = self.ids[color]
        self.object_xy = np.array(layout["xy"][color])

    def contacts_for(self, color):
        obj = self.geom_ids[color]
        return {self.fingers[b] for c in self.data.contact[:self.data.ncon]
                for a, b in ((c.geom1, c.geom2), (c.geom2, c.geom1))
                if a == obj and b in self.fingers}

    def finger_contacts(self):
        return self.contacts_for(next(color for color in self.ids if self.ids[color] == self.object_id))

    def depth(self):
        if self.renderer is None:
            self.image("front")
        self.renderer.update_scene(self.data, camera="front")
        self.renderer.enable_depth_rendering()
        try:
            return self.renderer.render().copy()
        finally:
            self.renderer.disable_depth_rendering()


def collect_pair(scene, output, train_layouts, seed):
    output.mkdir(parents=True, exist_ok=False)
    sim = SpatialSimulation(scene)
    records = []
    metadata = {"schema": SCHEMA, "fps": 30, "action_names": ACTION_NAMES,
                "source": "privileged_ik_physics_demonstrator", "explicit_splits": True,
                "scene_sha256": hashlib.sha256(Path(scene).read_bytes()).hexdigest(),
                "cameras": ["front", "wrist"], "episodes": records}
    try:
        for layout in [*layouts(train_layouts, "train", seed), *layouts(6, "validation", seed+1000)]:
            pair = []
            for color, prompt in PROMPTS.items():
                sim.setup(layout, color)
                rows = {k: [] for k in ("state", "action", "timestamp", "front", "wrist")}
                for target in expert_trajectory(sim, layout["support_m"]):
                    rows["state"].append(sim.state())
                    rows["timestamp"].append(sim.data.time)
                    rows["front"].append(sim.image("front"))
                    rows["wrist"].append(sim.image("wrist"))
                    sim.step(target)
                    rows["action"].append(sim.last_target.copy())
                record = {**layout, "id": len(records)+len(pair), "task": prompt, "color": color,
                          "frames": len(rows["state"]), "expert_success": bool(sim.success),
                          "final_height_m": sim.object_height}
                pair.append(record)
                folder = output/f"episode_{record['id']:05d}"
                folder.mkdir()
                for name, values in rows.items():
                    np.save(folder/f"{name}.npy", np.asarray(values))
            for record in pair:
                record["success"] = all(r["expert_success"] for r in pair)
                (output/f"episode_{record['id']:05d}"/"metadata.json").write_text(json.dumps(record, indent=2))
                print(json.dumps(record), flush=True)
            records.extend(pair)
            (output/"dataset.json").write_text(json.dumps(metadata, indent=2))
    finally:
        sim.close()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("base_scene", type=Path)
    p.add_argument("root", type=Path)
    p.add_argument("--train-layouts", type=int, default=18)
    p.add_argument("--seed", type=int, default=20261116)
    a = p.parse_args()
    a.root.mkdir(parents=True, exist_ok=False)
    scene = a.root/"scene.xml"
    prepare_scene(a.base_scene, scene)
    (a.root/"test.json").write_text(json.dumps(list(layouts(6, "test", a.seed+2000)), indent=2))
    collect_pair(scene, a.root/"data", a.train_layouts, a.seed)


if __name__ == "__main__":
    main()
