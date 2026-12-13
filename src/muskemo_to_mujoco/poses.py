"""Compare registered Blender samples at simultaneous joint coordinates."""

import csv

import mujoco as mj
import numpy as np

from .source import digest, keys, load, require, vec


def compare_poses(m, d, args, audit, forward):
    poses = load(args.poses)
    require(isinstance(poses, list) and poses, "Expected a nonempty array of poses")
    active = {m.joint(i).name for i in range(m.njnt)}
    labels = set()
    stats = audit["pose_test"] = dict(
        file=args.poses.name, sha256=digest(args.poses), samples=0, passed=False
    )
    peak = {}
    coverage = None
    with (args.out / "pose-errors.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["frame", "target", "name", "error_m"])
        for r in poses:
            keys(r, ["frame", "q", "sites", "origins", "lengths"], "pose")
            frame = str(r["frame"])
            require(frame not in labels, "Duplicate frame " + frame)
            labels.add(frame)
            mj.mj_resetData(m, d)
            require(
                isinstance(r["q"], dict) and set(r["q"]) == active,
                "Supply every live coordinate exactly once",
            )
            for n, x in r["q"].items():
                j = m.joint(n)
                require(np.isfinite(float(x)), f"Bad pose input {n}")
                if j.limited[0]:
                    require(
                        j.range[0] - 1e-10 <= float(x) <= j.range[1] + 1e-10,
                        "Pose outside limits " + n,
                    )
                d.qpos[j.qposadr[0]] = float(x)
            forward(m, d)
            targets = set()
            for kind in ("sites", "origins", "lengths"):
                for n, v in r.get(kind, {}).items():
                    targets.add((kind, n))
                    if kind == "lengths":
                        require(np.isfinite(float(v)) and float(v) > 0, "Bad reference path " + n)
                        err = float(abs(d.ten_length[m.tendon(n).id] - float(v)))
                    else:
                        x = d.site(n).xpos if kind == "sites" else d.body(n).xpos
                        err = float(np.linalg.norm(x - vec(v)))
                    w.writerow([frame, kind, n, err])
                    peak[kind] = max(err, peak.get(kind, 0.0))
            require(
                targets and (coverage is None or targets == coverage),
                "Require the same nonempty targets on every frame",
            )
            coverage = targets
            stats["samples"] += 1
    stats.update(
        max_error_m=peak,
        targets_per_frame=len(coverage),
        passed=max(peak.values()) <= args.length_tol,
    )
    require(stats["passed"], "Registered pose mismatch. See pose-errors.csv")
