"""Convert MuSkeMo component exports to MJCF and test them with MuJoCo."""

import argparse
import json
import sys
from pathlib import Path

import mujoco

from . import __version__
from .build import build
from .checks import check
from .source import digest, keys, load, network, positive, read_tables, require


def main(argv=None):
    p = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.ArgumentDefaultsHelpFormatter
    )
    p.add_argument(
        "--tables", type=Path, required=True, help="Directory of global SI export tables"
    )
    p.add_argument(
        "--out", type=Path, required=True, help="New directory for MJCF, audit and diagnostics"
    )
    p.add_argument("--spec", type=Path, help="JSON assumptions, constraints and optional actuators")
    p.add_argument(
        "--proxy-inertia",
        action="store_true",
        help="Use synthetic inertia for missing or invalid bodies, kinematics only",
    )
    p.add_argument(
        "--visuals", action="store_true", help="Copy and recenter global-space triangulated OBJs"
    )
    p.add_argument("--poses", type=Path, help="Registered multi-coordinate pose JSON")
    p.add_argument(
        "--reference",
        action="append",
        nargs=3,
        metavar=("MUSCLE", "COORDINATE", "SWEEP_CSV"),
        default=[],
        help="Compare against an independent hinge sweep, repeatable",
    )
    p.add_argument(
        "--length-tol", type=positive, default=1e-4, help="Maximum length or pose error in metres"
    )
    p.add_argument(
        "--arm-tol", type=positive, default=2e-4, help="Maximum hinge moment arm error in metres"
    )
    p.add_argument("--version", action="version", version="%(prog)s " + __version__)
    args = p.parse_args(argv)
    if args.out.exists():
        p.error("Choose a fresh --out directory")
    try:
        args.out.mkdir(parents=True)
    except OSError as exc:
        p.error(f"Cannot create output directory: {exc}")
    audit = dict(
        status="failed",
        converter_version=__version__,
        mujoco=mujoco.__version__,
        sources={},
        warnings=[],
        unrecognized_files=[],
        inertia_issues={},
        length_tol_m=args.length_tol,
        arm_tol_m=args.arm_tol,
        proxy_requested=args.proxy_inertia,
    )
    try:
        cfg = load(args.spec) if args.spec else {}
        keys(
            cfg,
            [
                "name",
                "assumptions",
                "fixed_bases",
                "axes",
                "lock",
                "gravity",
                "timestep",
                "limits",
                "damping",
                "expect_owners",
                "wrap_sides",
                "actuators",
                "pulses",
            ],
            "spec",
        )
        if cfg:
            require(
                isinstance(cfg.get("assumptions"), str) and cfg["assumptions"].strip(),
                "Document assumptions in the spec",
            )
        for k in [
            "axes",
            "limits",
            "damping",
            "expect_owners",
            "wrap_sides",
            "actuators",
            "pulses",
        ]:
            require(isinstance(cfg.get(k, {}), dict), k + " must be an object")
        for k in ["fixed_bases", "lock"]:
            v = cfg.get(k, [])
            require(
                isinstance(v, list) and len(set(v)) == len(v), k + " must be a list of unique names"
            )
        audit["spec"] = cfg
        if args.spec:
            audit["spec_sha256"] = digest(args.spec)
        tables = read_tables(args.tables, audit)
        net = network(tables, cfg, audit, args.proxy_inertia)
        markers = build(args, tables, cfg, net, audit)
        audit["xml_sha256"] = digest(args.out / "model.xml")
        check(args, cfg, net, markers, audit)
        # Validate the audit before allowing a model to be reported as successful.
        json.dumps(audit, allow_nan=False)
    except Exception as exc:
        audit["status"] = "failed"
        audit["error"] = type(exc).__name__ + ": " + str(exc)
        xml = args.out / "model.xml"
        if xml.exists():
            xml.rename(args.out / "rejected.xml")
        print(audit["error"], file=sys.stderr)
    try:
        report = json.dumps(audit, indent=2, allow_nan=False)
    except (ValueError, TypeError, OverflowError):
        report = json.dumps({"status": "failed", "error": audit["error"]})
    (args.out / "audit.json").write_text(report + "\n", encoding="utf-8")
    print(args.out, audit["status"], audit.get("compiled", ""))
    return int(audit["status"] == "failed")


if __name__ == "__main__":
    sys.exit(main())
