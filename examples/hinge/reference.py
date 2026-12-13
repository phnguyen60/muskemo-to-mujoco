"""Generate independent reference targets for the synthetic planar lever."""

import csv
import json
import math
from pathlib import Path


def generate(directory):
    radius, height = 0.06, 0.08
    poses = []
    with (directory / "sweep.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow(["angle_rad", "length_m", "moment_arm_m"])
        for i in range(-20, 21):
            q = i / 100
            x, y = radius * math.cos(q), radius * math.sin(q)
            length = math.hypot(x, y - height)
            # The signed arm is minus the derivative of length with respect to q.
            writer.writerow([q, length, height * x / length])
            if i % 10 == 0:
                poses.append(
                    {
                        "frame": i + 20,
                        "q": {"bend": q},
                        "sites": {"pull_ins": [x, y, 0]},
                        "lengths": {"pull": length},
                    }
                )
    (directory / "poses.json").write_text(json.dumps(poses, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    generate(Path(__file__).parent)
