"""Compile, check native arrays and compare one-axis trajectories."""

import csv
from pathlib import Path

import mujoco as mj
import numpy as np

from .source import digest, require


def jacobian(m, d):
    # 3.4 dense option vs newer compressed tendon arrays.
    if d.ten_J.ndim == 2:
        return d.ten_J
    a = m if hasattr(m, "ten_J_rowadr") else d
    dense = np.zeros((m.ntendon, m.nv))
    for i in range(m.ntendon):
        start = int(a.ten_J_rowadr[i])
        part = slice(start, start + int(a.ten_J_rownnz[i]))
        dense[i, a.ten_J_colind[part]] = d.ten_J[part]
    return dense


def sane(d):
    require(not np.any(d.warning.number), "MuJoCo emitted a simulation warning or reset")
    for a in (
        d.qpos,
        d.qvel,
        d.qacc,
        d.ten_length,
        d.ten_J,
        d.act,
        d.actuator_force,
        d.qfrc_actuator,
    ):
        require(np.isfinite(a).all(), "Nonfinite state")
    require((d.ten_length > 0).all(), "Zero-length tendon")


def forward(m, d):
    mj.mj_forward(m, d)
    sane(d)


def compare(m, d, request, args, index):
    path, coord, file = request
    require(m.joint(coord).type[0] == mj.mjtJoint.mjJNT_HINGE, "Reference sweep requires a hinge")
    q = int(m.joint(coord).qposadr[0])
    dof = int(m.joint(coord).dofadr[0])
    tid = m.tendon(path).id
    out = []
    mj.mj_resetData(m, d)
    with open(file, encoding="utf-8-sig", newline="") as f:
        reader = csv.DictReader(f)
        fields = reader.fieldnames or []
        require(len(fields) == len(set(fields)), "Duplicate sweep column")
        require({"angle_rad", "length_m", "moment_arm_m"} <= set(fields), "Missing sweep column")
        for r in reader:
            require(None not in r and None not in r.values(), "Sweep column count mismatch")
            a, L, A = [float(r[n]) for n in ("angle_rad", "length_m", "moment_arm_m")]
            require(np.isfinite([a, L, A]).all() and L > 0, "Bad sweep data")
            require(not out or a > out[-1][0], "Angles must increase")
            if r.get("angle_deg"):
                require(abs(np.degrees(a) - float(r["angle_deg"])) < 1e-5, "Degree/radian mismatch")
            if m.joint(coord).limited[0]:
                lo, hi = m.joint(coord).range
                require(lo - 1e-10 <= a <= hi + 1e-10, "Reference outside joint limits")
            d.qpos[q] = a
            forward(m, d)
            out.append([a, L, d.ten_length[tid], A, -jacobian(m, d)[tid, dof]])
    require(len(out) >= 3, "Need at least three reference samples")
    mat = np.array(out)
    # Compare signed arms in two ways. First directly via the MuJoCo Jacobian,
    # then with the same resolution and endpoint stencil as a numerical sweep.
    fd = -np.gradient(mat[:, 2], mat[:, 0])
    with (args.out / f"comparison-{index}.csv").open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(
            [
                "angle_rad",
                "reference_length_m",
                "mj_length_m",
                "reference_arm_m",
                "mj_exact_arm_m",
                "mj_grid_arm_m",
            ]
        )
        writer.writerows(np.column_stack((mat, fd)))
    lerr = float(max(abs(mat[:, 2] - mat[:, 1])))
    aerr = float(max(abs(mat[:, 4] - mat[:, 3])))
    gerr = float(max(abs(fd - mat[:, 3])))
    reverse = int(np.sum((mat[:, 3] * mat[:, 4] < 0) & (abs(mat[:, 3]) > args.arm_tol)))
    return dict(
        path=path,
        coordinate=coord,
        file=Path(file).name,
        sha256=digest(Path(file)),
        samples=len(out),
        max_length_error_m=lerr,
        max_exact_arm_error_m=aerr,
        max_grid_arm_error_m=gerr,
        resolved_sign_reversals=reverse,
        passed=lerr <= args.length_tol and aerr <= args.arm_tol and not reverse,
    )


def run(m, d, k=None):
    mj.mj_resetData(m, d)
    forward(m, d)
    forces = []
    states = []
    activation = []
    for j in range(80):
        if k is not None:
            d.ctrl[k] = 0.25 if j < 40 else 0.0
        mj.mj_step(m, d)
        sane(d)
        states.append(d.qpos.copy())
        activation.append(d.act.copy())
        forces.append(d.actuator_force.copy())
    return np.array(states), np.array(forces), np.array(activation)


def check(args, cfg, network, markers, audit):
    bodies, order, coords, paths = network
    m = mj.MjModel.from_xml_path(str(args.out / "model.xml"))
    d = mj.MjData(m)
    forward(m, d)
    require(
        (m.nbody - 1, m.njnt, m.ntendon, m.nu)
        == (
            len(order),
            len(coords) - len(set(cfg.get("lock", []))),
            len(paths),
            len(cfg.get("actuators", {})),
        ),
        "Compiled model counts differ",
    )
    audit["compiled"] = dict(
        bodies=m.nbody - 1,
        coordinates=m.nv,
        tendons=m.ntendon,
        actuators=m.nu,
        sites=m.nsite,
        total_mass_kg=float(m.body_mass.sum()),
        timestep_s=float(m.opt.timestep),
        mesh_count=m.nmesh,
    )
    for b in order:
        z = bodies[b]
        require(
            int(m.body(b).parentid[0])
            == (0 if z["parent"] == "ground" else m.body(z["parent"]).id),
            f"Parent mismatch {b}",
        )
        require(
            np.linalg.norm(d.body(b).xpos - z["origin"]) < 1e-7
            and np.linalg.norm(d.body(b).xipos - z["com"]) < 1e-7,
            f"Rest position mismatch {b}",
        )
        require(abs(m.body(b).mass[0] - z["mass"]) < 1e-8 * max(1, z["mass"]), f"Mass mismatch {b}")
        R = d.body(b).ximat.reshape(3, 3)
        tensor = R @ np.diag(m.body(b).inertia) @ R.T
        xx, yy, zz, xy, xz, yz = z["I"]
        ref = np.array([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]])
        require(
            np.linalg.norm(tensor - ref) < max(1e-11, 2e-5 * np.linalg.norm(ref)),
            f"Inertia not preserved {b}",
        )
    for n, k in coords.items():
        if n in cfg.get("lock", []):
            continue
        require(
            np.linalg.norm(d.xaxis[m.joint(n).id] - k["direction"]) < 1e-6, "Axis mismatch " + n
        )
    err = max([float(np.linalg.norm(d.site(n).xpos - v)) for n, v in markers.items()] + [0.0])
    audit["max_rest_site_error_m"] = err
    require(err <= 1e-7, "Site drift at rest")
    active = [m.joint(i).name for i in range(m.nv)]
    J = jacobian(m, d).copy()
    with (args.out / "rest.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["muscle", "path_length_m"] + ["minus_dL_dq__" + n for n in active])
        for name, points in paths.items():
            i = m.tendon(name).id
            length = float(d.ten_length[i])
            w.writerow([name, length, *(-J[i])])
            if not any(x["path"] == name for x in audit["wraps"]):
                direct = sum(np.linalg.norm(a["p"] - b["p"]) for a, b in zip(points, points[1:]))
                require(abs(length - direct) < 1e-7, "Rest path mismatch " + name)
            if name in audit["actuators"]:
                lo, hi = audit["actuators"][name]["lengthrange_m"]
                k = m.actuator(name).id
                a = audit["actuators"][name]
                a["rest_normalized_length"] = (length - a["LT_m"]) / a["L0_m"]
                a["active_bounds"] = m.actuator_gainprm[k, 4:6].tolist()
                a["rest_isometric_gain_N"] = float(
                    mj.mju_muscleGain(
                        d.actuator_length[k],
                        0.0,
                        m.actuator_lengthrange[k],
                        m.actuator_acc0[k],
                        m.actuator_gainprm[k, :9],
                    )
                )
                if abs(a["rest_isometric_gain_N"]) < 1e-12:
                    audit["warnings"].append(
                        name
                        + " has zero active gain at rest. Review pose and fiber/tendon lengths."
                    )
                require(lo <= length <= hi, f"{name} rest length outside actuator range")
    # Move each coordinate independently in both directions. Check that all sites
    # follow the correct subtree and that signed tendon derivatives agree.
    rows = []
    max_site = 0.0
    audit["neutral_derivative_error"] = {}
    for j, n in enumerate(active):
        desc = coords[n]
        axis = np.array(desc["direction"])
        pivot = bodies[desc["body"]]["origin"]
        branch = set()
        for b in order:
            if b == desc["body"] or bodies[b]["parent"] in branch:
                branch.add(b)
        vals = []
        for sign in (-1, 1):
            delta = sign * (0.01 if desc["type"] == "hinge" else 0.001)
            if m.jnt_limited[j]:
                delta = np.clip(delta, *m.jnt_range[j])
            mj.mj_resetData(m, d)
            d.qpos[m.jnt_qposadr[j]] = delta
            forward(m, d)
            vals.append(d.ten_length.copy())
            for pts in paths.values():
                for point in pts:
                    x = point["p"]
                    if point["body"] in branch:
                        if desc["type"] == "slide":
                            x = x + axis * delta
                        else:
                            v = x - pivot
                            x = (
                                pivot
                                + v * np.cos(delta)
                                + np.cross(axis, v) * np.sin(delta)
                                + axis * np.dot(axis, v) * (1 - np.cos(delta))
                            )
                    max_site = max(max_site, float(np.linalg.norm(x - d.site(point["name"]).xpos)))
        mj.mj_resetData(m, d)
        forward(m, d)
        deriv = J[:, j]
        h = 1e-6 if desc["type"] == "hinge" else 1e-7
        lo, hi = (-h, h)
        if m.jnt_limited[j]:
            lo = max(lo, m.jnt_range[j, 0])
            hi = min(hi, m.jnt_range[j, 1])
        v = []
        for change in (lo, hi, 0.0):
            d.qpos[m.jnt_qposadr[j]] = change
            forward(m, d)
            v.append(d.ten_length.copy())
        err = float(np.max(abs((v[1] - v[0]) / (hi - lo) - deriv), initial=0.0))
        audit["neutral_derivative_error"][n] = err
        require(err <= 1e-5, "Check route continuity or tendon Jacobian for " + n)
        for i in range(m.ntendon):
            rows.append(
                [
                    n,
                    desc["type"],
                    m.tendon(i).name,
                    vals[0][i],
                    d.ten_length[i],
                    vals[1][i],
                    -deriv[i],
                ]
            )
    audit["max_pose_site_error_m"] = max_site
    require(max_site < 1e-7, "Posed site drift")
    with (args.out / "probes.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(
            [
                "coordinate",
                "type",
                "path",
                "negative_length_m",
                "neutral_length_m",
                "positive_length_m",
                "minus_dL_dq_at_rest",
            ]
        )
        w.writerows(rows)
    audit["comparisons"] = []
    for idx, req in enumerate(args.reference, 1):
        audit["comparisons"].append(compare(m, d, req, args, idx))
    require(
        all(x["passed"] for x in audit["comparisons"]),
        "A reference comparison failed. Review comparison files and source poses.",
    )
    if args.poses:
        from .poses import compare_poses

        compare_poses(m, d, args, audit, forward)
    baseline, zero_forces, _ = run(m, d)
    audit["zero_control_max_abs_q"] = {
        n: float(abs(baseline[:, i]).max()) for i, n in enumerate(active)
    }
    audit["zero_control_steps"] = len(baseline)
    pulses = cfg.get("pulses", {})
    require(
        set(pulses) == set(audit["actuators"]),
        "Specify a pulse coordinate and expected sign for every actuator",
    )
    audit["pulse_tests"] = {}
    for name, condition in pulses.items():
        require(
            isinstance(condition, list) and len(condition) == 2,
            "Expected [coordinate, sign] for " + name,
        )
        coord, sign = condition
        require(coord in active, f"Unknown or locked pulse coordinate {coord}")
        require(
            type(sign) in (int, float) and sign in (-1, 1), "Expected pulse sign must be +1 or -1"
        )
        q = m.joint(coord).qposadr[0]
        k = m.actuator(name).id
        motion, forces, activation = run(m, d, k)
        response = float(motion[39, q] - baseline[39, q])
        audit["pulse_tests"][name] = dict(
            coordinate=coord,
            expected_sign=sign,
            delta_q_at_step40=response,
            baseline_q_at_step40=float(baseline[39, q]),
            activation_at_step40=float(activation[39, m.actuator_actadr[k]]),
            max_force_change_N=float(abs(forces[:, k] - zero_forces[:, k]).max()),
            peak_abs_force_N=float(abs(forces[:, k]).max()),
        )
        audit["pulse_tests"][name]["passed"] = bool(sign * response > 1e-10)
    failed = [n for n, r in audit["pulse_tests"].items() if not r["passed"]]
    require(not failed, f"Absent or reversed pulse responses for {failed}")
    audit["status"] = (
        "tested_actuation"
        if pulses
        else ("proxy_kinematics" if audit["inertia_issues"] else "tested_geometry")
    )
