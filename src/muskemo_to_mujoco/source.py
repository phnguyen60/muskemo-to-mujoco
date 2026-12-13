"""Read global SI MuSkeMo tables. All positions refer to the same neutral pose."""

import csv
import hashlib
import json
import re

import numpy as np

KINDS = {
    "BODY_name": "bodies",
    "JOINT_name": "joints",
    "MUSCLE_point_name": "muscles",
    "WRAP_name": "wraps",
    "CONTACT_name": "contacts",
    "FRAME_name": "frames",
}
AXES = ("Tx", "Ty", "Tz", "Rx", "Ry", "Rz")


def require(condition, message):
    if not condition:
        raise ValueError(message)


def keys(obj, allowed, label):
    require(isinstance(obj, dict), f"{label} must be an object")
    require(
        not set(obj) - set(allowed), f"{label}: unknown fields {sorted(set(obj) - set(allowed))}"
    )


def vec(values, n=3):
    v = np.array(values, dtype=float)
    require(v.shape == (n,) and np.isfinite(v).all(), f"Expected {n} finite values, got {values}")
    return v


def positive(x):
    x = float(x)
    require(np.isfinite(x) and x > 0, f"Expected positive finite value, got {x}")
    return x


def unique(pairs):
    out = {}
    for k, v in pairs:
        require(k not in out, f"Duplicate JSON key {k}")
        out[k] = v
    return out


def load(path):
    def finite_number(value):
        require(np.isfinite(float(value)), f"Invalid JSON number {value}")
        return float(value)

    return json.loads(
        path.read_text(encoding="utf-8"),
        object_pairs_hook=unique,
        parse_float=finite_number,
        parse_constant=finite_number,
    )


def digest(f):
    return hashlib.sha256(f.read_bytes()).hexdigest()


def named(name):
    require(
        name and not any(x.isspace() for x in name),
        f"Use a unique nonempty identifier without whitespace: {name!r}",
    )
    return name


def pos(r):
    return vec([r["pos_x_in_global(m)"], r["pos_y_in_global"], r["pos_z_in_global"]])


def rotation(r):
    q = vec([r[f"or_{k}_in_global(quat)"] for k in "wxyz"], 4)
    require(abs(np.linalg.norm(q) - 1) < 1e-4, "Global joint or wrap quaternion is not unit length")
    w, x, y, z = q / np.linalg.norm(q)
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
        ]
    )


def inertia(r):
    info = [
        float(r[k])
        for k in (
            "mass(kg)",
            "COM_x_in_global",
            "COM_y_in_global",
            "COM_z_in_global",
            "Ixx(kg*m^2)_about_COM_in_global",
            "Iyy_in_global",
            "Izz_in_global",
            "Ixy_in_global",
            "Ixz_in_global",
            "Iyz_in_global",
        )
    ]
    return info[0], np.array(info[1:4]), np.array(info[4:])


def valid_inertia(m, c, i):
    if not (np.isfinite(m) and m > 0 and np.isfinite(c).all() and np.isfinite(i).all()):
        return "missing or nonpositive mass, missing COM or nonfinite inertia"
    a, b, d, x, y, z = i
    p = np.linalg.eigvalsh([[a, x, y], [x, b, z], [y, z, d]])
    if p[0] <= 0 or p[2] > p[0] + p[1] + 1e-14:
        return "invalid principal moments " + str(p.tolist())
    return None


def split(s):
    return [t.strip() for t in s.rstrip(";").split(";")] if s.strip("; ") else []


def read_tables(directory, audit):
    require(directory.is_dir(), "Pass a directory of neutral MuSkeMo component tables")
    tables = {}
    for f in sorted(directory.iterdir()):
        if f.suffix.lower() not in (".csv", ".tsv", ".txt") or not f.is_file():
            continue
        require(not f.is_symlink(), "Use regular files for component tables")
        with f.open(encoding="utf-8-sig", newline="") as stream:
            first = stream.readline()
            matches = [
                (t, d)
                for k, t in KINDS.items()
                for d in [",", "\t", ";"]
                if first.startswith(k + d)
            ]
            if not matches:
                audit["unrecognized_files"].append(f.name)
                continue
            t, d = matches[0]
            require(
                t not in tables, f"Two {t} tables. Stage just one reviewed export of each type."
            )
            stream.seek(0)
            rows = csv.DictReader(stream, delimiter=d, skipinitialspace=False)
            require(
                len(set(rows.fieldnames)) == len(rows.fieldnames), f"Duplicate column in {f.name}"
            )
            tables[t] = []
            for i, r in enumerate(rows, 2):
                require(
                    None not in r and None not in r.values(), f"Column count mismatch {f.name}:{i}"
                )
                tables[t].append({k: v.strip() for k, v in r.items()})
            audit["sources"][t] = dict(file=f.name, sha256=digest(f), rows=len(tables[t]))
    require(
        tables.get("bodies") and tables.get("joints"),
        "Require nonempty Bodies and Joint centers tables",
    )
    if audit["unrecognized_files"]:
        audit["warnings"].append(
            "Review unrecognized files. Only recognized global component tables are imported."
        )
    for key in KINDS.values():
        tables.setdefault(key, [])
    if not tables["muscles"]:
        audit["warnings"].append(
            "No muscle paths imported. Confirm that this is an intentional skeleton-only run."
        )
    return tables


def network(tables, cfg, audit, proxy):
    bodies = {}
    for r in tables["bodies"]:
        name = named(r["BODY_name"])
        require(
            name not in bodies and name not in ("ground", "world", "not_assigned"),
            f"Duplicate or reserved body {name}",
        )
        m, c, i = inertia(r)
        issue = valid_inertia(m, c, i)
        if issue:
            audit["inertia_issues"][name] = issue
        bodies[name] = dict(mass=m, com=c, I=i, geometry=r.get("Geometry", ""), defect=issue)
    incoming = {}
    coords = {}
    joints = set()
    for r in tables["joints"]:
        n = named(r["JOINT_name"])
        p, b = r["parent_body"], r["child_body"]
        require(
            n not in joints
            and b in bodies
            and b not in incoming
            and (p in bodies or p == "ground")
            and p != b,
            f"Invalid joint {n}, duplicated or unassigned parent or child, or closed chain",
        )
        joints.add(n)
        Q = rotation(r)
        incoming[b] = p
        bodies[b].update(parent=p, origin=pos(r), joint=n, dofs=[])
        for j, axis in enumerate(AXES):
            k = r["coordinate_" + axis]
            if not k:
                continue
            require(
                named(k) not in coords and k != "not_assigned",
                f"Duplicate or invalid coordinate {k}",
            )
            coords[k] = dict(
                joint=n,
                axis=axis,
                direction=Q[:, j % 3].tolist(),
                type="slide" if j < 3 else "hinge",
                body=b,
            )
            bodies[b]["dofs"].append(k)
    orphan = set(bodies) - set(incoming)
    audit["unattached_bodies"] = sorted(orphan)
    audit["coordinates"] = coords
    require(
        set(cfg.get("fixed_bases", [])) == orphan,
        f"Unattached bodies {sorted(orphan)}. Review and list intended roots in fixed_bases.",
    )
    for b in orphan:
        bodies[b].update(parent="ground", origin=np.zeros(3), joint=None, dofs=[])
    order = []
    while len(order) < len(bodies):
        ready = [
            b
            for b, z in bodies.items()
            if b not in order and (z["parent"] == "ground" or z["parent"] in order)
        ]
        require(ready, "Cycle in body hierarchy")
        order += ready
    if audit["inertia_issues"]:
        require(
            proxy,
            "Invalid body data. See inertia_issues. Correct the input or explicitly choose --proxy-inertia for geometry tests.",
        )
    for b, z in bodies.items():
        if z["defect"] and proxy:
            z.update(mass=1.0, com=z["origin"], I=np.array([0.01, 0.01, 0.01, 0.0, 0.0, 0.0]))
    for key in ("limits", "damping", "lock", "axes"):
        require(not set(cfg.get(key, {})) - set(coords), f"{key} has unknown coordinate names")
    for n, axis in cfg.get("axes", {}).items():
        v = vec(axis)
        require(abs(np.linalg.norm(v) - 1) < 1e-5, f"Normalize axis {n}")
        coords[n]["direction"] = (v / np.linalg.norm(v)).tolist()
    for n in cfg.get("lock", []):
        require(
            n not in cfg.get("limits", {}) and n not in cfg.get("damping", {}),
            f"Locked coordinate {n} has limits or damping",
        )
    paths = {}
    for r in tables["muscles"]:
        point = named(r["MUSCLE_point_name"])
        match = re.fullmatch(r"(.+)_(or|via[1-9][0-9]*|ins)", point)
        require(match, f"Unrecognized point suffix {point}")
        n, tag = match.groups()
        pts = paths.setdefault(n, [])
        require(
            (not pts and tag == "or")
            or (pts and pts[-1]["tag"] != "ins" and tag in ("via" + str(len(pts)), "ins")),
            f"Check point order, numbering or duplicates at {point}",
        )
        b = r["parent_body_name"]
        require(b in bodies, f"Point {point} has unknown owner {b}")
        pars = {
            k: r.get(k, "")
            for k in (
                "optimal_fiber_length(m)",
                "tendon_slack_length(m)",
                "F_max(N)",
                "pennation_angle(deg)",
            )
        }
        require(not pts or pars == pts[0]["parameters"], f"Inconsistent muscle fields on {point}")
        pts.append(dict(name=point, tag=tag, body=b, p=pos(r), parameters=pars))
    for n, pts in paths.items():
        require(pts[-1]["tag"] == "ins", f"No insertion for {n}")
        require(
            all(np.linalg.norm(a["p"] - b["p"]) > 1e-10 for a, b in zip(pts, pts[1:])),
            f"Coincident points for {n}",
        )
    audit["paths"] = {
        n: dict(owners=[r["body"] for r in pts], parameters=pts[0]["parameters"])
        for n, pts in paths.items()
    }
    for n, owners in cfg.get("expect_owners", {}).items():
        require(
            n in paths and owners == audit["paths"][n]["owners"],
            f"Wrong ordered attachments on {n}",
        )
    return bodies, order, coords, paths
