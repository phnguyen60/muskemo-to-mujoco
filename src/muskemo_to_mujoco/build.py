"""Construct neutral MJCF in SI, using parent-relative, world-aligned body frames."""

import xml.etree.ElementTree as ET

import numpy as np

from .source import digest, keys, named, pos, positive, require, rotation, split, vec


def fmt(a):
    return " ".join(f"{float(v):.15g}" for v in a)


def add(el, tag, **kwargs):
    return ET.SubElement(el, tag, {k: str(v) for k, v in kwargs.items()})


def export_obj(source, out, offset):
    # Strip other data, especially material file references. Positive OBJ indices only.
    vertices = []
    nf = 0
    with source.open(encoding="utf8") as fr, out.open("w") as fw:
        for raw in fr:
            p = raw.split("#")[0].split()
            if not p:
                continue
            if p[0] == "v":
                vertices.append(vec(p[1:4]) - offset)
                fw.write("v " + fmt(vertices[-1]) + "\n")
            elif p[0] == "f":
                ids = [int(t.split("/")[0]) for t in p[1:]]
                require(
                    len(set(ids)) == len(ids)
                    and len(ids) in (3, 4)
                    and max(ids) <= len(vertices)
                    and min(ids) > 0,
                    f"Expected triangular or quad global OBJ with positive indices: {source}",
                )
                for j in range(1, len(ids) - 1):
                    a, b, c = (vertices[k - 1] for k in (ids[0], ids[j], ids[j + 1]))
                    require(np.any(np.cross(b - a, c - a)), "Degenerate OBJ triangle")
                    fw.write(f"f {ids[0]} {ids[j]} {ids[j + 1]}\n")
                    nf += 1
    require(nf > 0 and len(vertices) >= 4, f"No valid mesh {source}")


def build(args, tables, cfg, network, audit):
    bodies, order, coords, paths = network
    act = cfg.get("actuators", {})
    require(
        not act or not audit["inertia_issues"],
        "Proxy inertias are for geometry only. Supply explicit, defensible body properties before actuating.",
    )
    root = ET.Element("mujoco", model=cfg.get("name", "MuSkeMo transfer"))
    add(
        root,
        "compiler",
        angle="radian",
        inertiafromgeom="false",
        autolimits="true",
        balanceinertia="false",
    )
    gravity = vec(cfg.get("gravity", [0, 0, 0]))
    add(
        root,
        "option",
        gravity=fmt(gravity),
        timestep=positive(cfg.get("timestep", 0.001)),
        integrator="implicitfast",
        jacobian="dense",
    )
    audit["gravity"] = gravity.tolist()
    audit["warnings"].append(
        "Contact points are sites only. No ground, self-collision, skin or aerodynamics."
    )
    if not np.any(gravity):
        audit["warnings"].append("Zero-gravity diagnostic setting.")
    if tables["frames"]:
        audit["warnings"].append(
            "Used global rest data. Auxiliary anatomical frames remain in source tables."
        )
    assets = add(root, "asset")
    world = add(root, "worldbody")
    tendon = add(root, "tendon")
    motor = add(root, "actuator")
    xyz = {"ground": np.zeros(3)}
    elements = {"ground": world}
    audit["body_map"] = {}
    audit["assets"] = {}
    for b in order:
        z = bodies[b]
        p = z["parent"]
        xyz[b] = z["origin"]
        el = elements[b] = add(elements[p], "body", name=b, pos=fmt(xyz[b] - xyz[p]))
        audit["body_map"][b] = dict(parent=p, joint=z["joint"], rest_origin_m=xyz[b].tolist())
        add(el, "inertial", pos=fmt(z["com"] - xyz[b]), mass=z["mass"], fullinertia=fmt(z["I"]))
        active = [n for n in z["dofs"] if n not in cfg.get("lock", [])]
        if len(active) > 1:
            audit["warnings"].append(
                f"{b} uses ordered local Tx Ty Tz Rx Ry Rz. Check coupled motion separately."
            )
        for n in active:
            k = coords[n]
            lim = cfg.get("limits", {}).get(n)
            damp = float(cfg.get("damping", {}).get(n, 0))
            require(np.isfinite(damp) and damp >= 0, "Damping must be finite and nonnegative")
            j = add(el, "joint", name=n, type=k["type"], axis=fmt(k["direction"]), damping=damp)
            if lim is not None:
                x, y = vec(lim, 2)
                require(x <= 0 <= y and x < y, f"{n}: limits must include the rest value of zero")
                j.set("range", fmt([x, y]))
            else:
                audit.setdefault("unbounded_coordinates", []).append(n)
        if args.visuals and z["geometry"] not in ("", "no geometry", "not_assigned"):
            for rel in split(z["geometry"]):
                f = (args.tables / rel.replace(chr(92), "/")).resolve()
                require(
                    f.is_relative_to(args.tables.resolve())
                    and f.suffix.lower() == ".obj"
                    and f.is_file(),
                    f"Expected local global-space OBJ in tables folder: {rel}",
                )
                ident = "visual_" + str(len(audit["assets"]))
                dest = args.out / "meshes" / (ident + ".obj")
                dest.parent.mkdir(exist_ok=True)
                export_obj(f, dest, xyz[b])
                audit["assets"][ident] = dict(body=b, source=rel, sha256=digest(f))
                add(assets, "mesh", name=ident, file="meshes/" + dest.name, inertia="shell")
                add(
                    el,
                    "geom",
                    type="mesh",
                    mesh=ident,
                    contype=0,
                    conaffinity=0,
                    rgba=".82 .76 .64 1",
                    group=2,
                )
    if not audit["assets"]:
        audit["warnings"].append(
            "No visual OBJ meshes loaded. Tendons, joint and COM markers are diagnostic."
        )
        for b in order:
            z = bodies[b]
            add(
                elements[b],
                "site",
                name="COM_" + b,
                pos=fmt(z["com"] - xyz[b]),
                size=".002",
                rgba=".1 .6 .9 .8",
            )
            add(
                elements[b],
                "site",
                name="pivot_" + b,
                pos="0 0 0",
                size=".0015",
                rgba=".3 .9 .6 .9",
            )
            if z["parent"] != "ground" and np.linalg.norm(xyz[b] - xyz[z["parent"]]) > 1e-7:
                add(
                    elements[z["parent"]],
                    "geom",
                    type="capsule",
                    size=".0013",
                    fromto=fmt([0, 0, 0, *(xyz[b] - xyz[z["parent"]])]),
                    contype=0,
                    conaffinity=0,
                    rgba=".76 .8 .82 .6",
                )
    markers = {}

    def site(b, n, x):
        require(b in bodies and n not in markers, f"Bad site {n} on {b}")
        add(elements[b], "site", name=n, pos=fmt(x - xyz[b]), size=".0013", rgba=".92 .64 .15 1")
        markers[n] = x

    for r in tables["contacts"]:
        site(r["parent_body"], "contact_" + named(r["CONTACT_name"]), pos(r))
    for pts in paths.values():
        for pt in pts:
            site(pt["body"], pt["name"], pt["p"])
    attachments = {}
    side = cfg.get("wrap_sides", {})
    used = set()
    audit["wraps"] = []
    for r in tables["wraps"]:
        w = named(r["WRAP_name"])
        typ = r["WRAP_type"].lower()
        require(
            typ in ("sphere", "cylinder"),
            f"Unsupported wrap {typ} on {w}. Preserve and resolve explicitly.",
        )
        b = r["parent_body"]
        require(b in bodies, f"Unowned wrap {w}")
        center = pos(r)
        radius = positive(r["dimension1"])
        options = dict(
            name=w,
            type=typ,
            pos=fmt(center - xyz[b]),
            contype=0,
            conaffinity=0,
            rgba=".36 .65 .9 .22",
            group=3,
        )
        if typ == "cylinder":
            z = rotation(r)[:, 2]
            options.update(zaxis=fmt(z), size=fmt([radius, positive(r["dimension2"]) / 2]))
        else:
            options["size"] = radius
        add(elements[b], "geom", **options)
        names = split(r["target_muscles"])
        idx = split(r["pre_wrap_muscle_points"])
        require(len(names) == len(idx), f"{w} targets do not match point indices")
        for path, number in zip(names, idx):
            i = int(number)
            require(
                path in paths and 1 <= i < len(paths[path]) and (path, i) not in attachments,
                f"Bad or overlapping wrap at {w} {path} {number}",
            )
            rec = {"geom": w}
            code = f"{w}/{path}"
            if code in side:
                off = vec(side[code])
                radial = off if typ == "sphere" else off - z * np.dot(off, z)
                require(np.linalg.norm(radial) > radius, f"{code} side offset lies inside the wrap")
                sn = "side_" + str(len(attachments))
                site(b, sn, center + off)
                rec["sidesite"] = sn
                used.add(code)
            else:
                audit["warnings"].append(
                    code + " uses shortest-path wrapping. Verify side across motion."
                )
            for pt in paths[path][i - 1 : i + 1]:
                off = pt["p"] - center
                radial = off if typ == "sphere" else off - z * np.dot(off, z)
                require(np.linalg.norm(radial) > radius, f"{pt['name']} is inside wrap {w}")
            attachments[path, i] = rec
            audit["wraps"].append(dict(path=path, pre_point=i, **rec))
    require(used == set(side), "Unknown wrap_sides entry")
    if tables["wraps"]:
        audit["warnings"].append(
            "Analytic MuJoCo wraps. Cylinders are infinite for routing. Validate projected lengths, side and continuity."
        )
    for n, pts in paths.items():
        t = add(tendon, "spatial", name=n, width=".001", rgba=".8 .13 .1 1")
        for i, pt in enumerate(pts, 1):
            add(t, "site", site=pt["name"])
            if (n, i) in attachments:
                add(t, "geom", **attachments[n, i])
    audit["actuators"] = {}
    for name, a in act.items():
        require(name in paths, f"Unknown actuator path {name}")
        keys(a, ("source", "force_N", "lengthrange_m", "range", "evidence"), "actuator " + name)
        require(
            isinstance(a.get("evidence"), str) and a["evidence"].strip(),
            f"Identify evidence or assumption for {name}",
        )
        require(
            a.get("source") in ("explicit", "table"),
            f"Choose explicit or table actuator for {name}",
        )
        r = vec(a["range"], 2)
        require(0 < r[0] < r[1], "Invalid normalized muscle range")
        if a["source"] == "table":
            require(
                "force_N" not in a and "lengthrange_m" not in a, "Ambiguous actuator properties"
            )
            pars = paths[name][0]["parameters"]

            def parameter(field):
                try:
                    return positive(pars[field])
                except (TypeError, ValueError) as exc:
                    raise ValueError(
                        f"{name} requires positive {field}, got {pars[field]!r}"
                    ) from exc

            force = parameter("F_max(N)")
            lt = float(pars["tendon_slack_length(m)"])
            require(
                lt >= 0 and np.isfinite(lt) and float(pars["pennation_angle(deg)"]) == 0,
                f"{name}: require nonnegative slack and zero pennation, or an explicit effective model",
            )
            lr = lt + parameter("optimal_fiber_length(m)") * r
        else:
            force = positive(a["force_N"])
            lr = vec(a["lengthrange_m"], 2)
        require(0 < lr[0] < lr[1], "Invalid physical muscle range")
        L0 = (lr[1] - lr[0]) / (r[1] - r[0])
        LT = lr[0] - r[0] * L0
        require(LT >= -1e-10 and np.isfinite(L0 + LT), f"{name} implies negative tendon length")
        add(
            motor,
            "muscle",
            name=name,
            tendon=name,
            force=force,
            lengthrange=fmt(lr),
            range=fmt(r),
            ctrllimited="true",
            ctrlrange="0 1",
        )
        audit["actuators"][name] = dict(
            force_N=force,
            L0_m=float(L0),
            LT_m=float(LT),
            lengthrange_m=lr.tolist(),
            evidence=a["evidence"],
        )
    ET.indent(root)
    ET.ElementTree(root).write(args.out / "model.xml", encoding="utf-8", xml_declaration=True)
    return markers
