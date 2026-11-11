"""Evaluate every requested seed and retain failures, model identity and traces."""
import argparse
import json
from pathlib import Path
from .cli import rollout
from .data import TASK


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", required=True)
    parser.add_argument("--url", default="ws://127.0.0.1:8765")
    parser.add_argument("--output", required=True)
    parser.add_argument("--start-seed", type=int, default=2000)
    parser.add_argument("--episodes", type=int, default=10)
    parser.add_argument("--seconds", type=float, default=25)
    parser.add_argument("--prompt", default=TASK)
    args = parser.parse_args()
    if args.episodes < 1:
        parser.error("episodes must be positive")
    output = Path(args.output)
    output.mkdir(parents=True, exist_ok=False)
    results = []
    for seed in range(args.start_seed, args.start_seed + args.episodes):
        result = rollout(args.scene, args.url, args.prompt, seed, args.seconds, output / f"seed_{seed}")
        results.append(result)
        print(json.dumps(result), flush=True)
        success = sum(r["success"] for r in results)
        summary = {"completed": len(results), "requested": args.episodes, "successes": success,
                   "success_rate": success / len(results), "scene_seeds": [r["seed"] for r in results],
                   "all_results": results, "hardware_validated": False,
                   "scope": "Single red cube, same simulated cameras/gripper, randomized XY positions; small sample"}
        (output / "summary.json").write_text(json.dumps(summary, indent=2))
    print(json.dumps({k: v for k, v in summary.items() if k != "all_results"}, indent=2))


if __name__ == "__main__":
    main()
