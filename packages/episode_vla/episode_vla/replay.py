"""Render a recorded policy rollout at high resolution and verify its physics trace.

This is a presentation replay of actual recorded VLA commands, not a new policy
evaluation. Every replayed object height must agree with the original trace.
"""
import argparse
import json
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw
import imageio.v2 as imageio
from .simulation import Simulation


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--scene", required=True)
    p.add_argument("--run", required=True)
    p.add_argument("--output", required=True)
    args = p.parse_args()
    run = Path(args.run)
    report = json.loads((run / "result.json").read_text())
    sim = Simulation(args.scene, image_size=640)
    sim.reset(report["seed"])
    writer = imageio.get_writer(args.output, fps=sim.fps, quality=8)
    max_error, last = 0., None
    try:
        for line in (run / "trace.jsonl").read_text().splitlines():
            row = json.loads(line)
            sim.hold() if row["action"] is None else sim.step(row["action"])
            error = abs(sim.object_height - row["object_height_m"])
            max_error = max(max_error, error)
            if error > 1e-5:
                raise RuntimeError(f"Replay diverged from recorded physics: {error} m")
            canvas = Image.new("RGB", (960, 640), (17, 24, 35))
            canvas.paste(Image.fromarray(sim.image("front")), (0, 0))
            canvas.paste(Image.fromarray(sim.image("wrist")).resize((320, 320)), (640, 0))
            draw = ImageDraw.Draw(canvas)
            draw.rectangle((0, 0, 640, 30), fill=(17, 24, 35))
            draw.text((12, 9), "Episode1 | Recorded VLA policy rollout | Physics simulation", fill="white")
            lines = ["SmolVLA + continuous joint servo", "Manufacturer Episode1 arm model", "Assumed parallel gripper", "",
                     f"Held-out scene seed: {report['seed']}", f"Time: {row['t']:.2f} s",
                     f"Object height: {100 * sim.object_height:.1f} cm",
                     f"Finger contacts: {len(sim.finger_contacts())}/2", "",
                     "SUCCESS" if row["success"] else "RUNNING", "",
                     "Policy: images + language + joints", "No expert fallback during rollout", "No object weld or teleport"]
            for i, text in enumerate(lines):
                draw.text((654, 340 + i * 19), text, fill=(120, 232, 185) if text == "SUCCESS" else "white")
            writer.append_data(np.asarray(canvas))
            last = canvas
        if last:
            last.save(Path(args.output).with_suffix(".png"))
        Path(args.output).with_suffix(".json").write_text(json.dumps({"source_run": str(run), "max_height_replay_error_m": max_error,
            "kind": "high_resolution_replay_of_recorded_VLA_actions", "original_result": report}, indent=2))
    finally:
        writer.close()
        sim.close()


if __name__ == "__main__":
    main()
