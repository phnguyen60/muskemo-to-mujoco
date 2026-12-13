"""End-to-end checks with hand-specified geometry and analytical expectations."""

import csv
import hashlib
import io
import json
import shutil
import tempfile
import unittest
from contextlib import redirect_stderr, redirect_stdout
from pathlib import Path

import mujoco

from muskemo_to_mujoco.cli import main

EXAMPLE = Path(__file__).resolve().parents[1] / "examples" / "hinge"


class ConversionTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.base = Path(temp.name)
        self.tables = self.base / "tables"
        self.out = self.base / "result"
        shutil.copytree(EXAMPLE / "tables", self.tables)
        self.spec = json.loads((EXAMPLE / "spec.json").read_text())

    def edit(self, file, old, new):
        path = self.tables / file
        data = path.read_text()
        self.assertIn(old, data)
        path.write_text(data.replace(old, new))

    def convert(self, *extra, spec=None, failure=None):
        args = ["--tables", self.tables, "--out", self.out, *extra]
        if spec is not None:
            path = self.base / "spec.json"
            path.write_text(json.dumps(spec))
            args.extend(["--spec", path])
        with redirect_stderr(io.StringIO()), redirect_stdout(io.StringIO()):
            code = main(list(map(str, args)))
        raw = (self.out / "audit.json").read_text()
        audit = json.loads(raw)
        self.assertEqual(code, int(failure is not None), audit.get("error"))
        if failure:
            self.assertIn(failure, audit["error"])
            self.assertEqual(audit["status"], "failed")
            self.assertFalse((self.out / "model.xml").exists())
        else:
            self.assertNotIn(str(self.base), raw)
            xml = self.out / "model.xml"
            self.assertEqual(hashlib.sha256(xml.read_bytes()).hexdigest(), audit["xml_sha256"])
            model = mujoco.MjModel.from_xml_path(str(xml))
            mujoco.mj_step(model, mujoco.MjData(model))
        return audit

    def test_analytic_hinge(self):
        a = self.convert(
            "--reference",
            "pull",
            "bend",
            EXAMPLE / "sweep.csv",
            "--poses",
            EXAMPLE / "poses.json",
            spec=self.spec,
        )
        self.assertEqual(a["status"], "tested_actuation")
        self.assertEqual(a["zero_control_steps"], 80)
        self.assertGreater(a["pulse_tests"]["pull"]["delta_q_at_step40"], 0)
        self.assertEqual(a["pose_test"]["samples"], 5)
        test = a["comparisons"][0]
        self.assertEqual(test["samples"], 41)
        self.assertLess(test["max_length_error_m"], 1e-12)
        self.assertLess(test["max_exact_arm_error_m"], 1e-12)
        with (self.out / "rest.csv").open() as stream:
            row = next(csv.DictReader(stream))
        self.assertAlmostEqual(float(row["path_length_m"]), 0.1)
        self.assertAlmostEqual(float(row["minus_dL_dq__bend"]), 0.048)

    def test_explicit_actuator(self):
        self.spec["actuators"]["pull"].update(
            source="explicit", force_N=1, lengthrange_m=[0.08, 0.12]
        )
        a = self.convert(spec=self.spec)
        self.assertAlmostEqual(a["actuators"]["pull"]["L0_m"], 0.08)

    def test_geometry_only(self):
        a = self.convert()
        self.assertEqual(a["status"], "tested_geometry")
        self.assertEqual(a["compiled"]["actuators"], 0)
        self.assertEqual(a["comparisons"], [])

    def test_skeleton_only(self):
        (self.tables / "muscles.csv").unlink()
        self.assertEqual(self.convert()["compiled"]["tendons"], 0)

    def test_locked_hinge(self):
        a = self.convert(spec={"assumptions": "Fixed lever", "lock": ["bend"]})
        self.assertEqual(a["compiled"]["coordinates"], 0)

    def test_slide(self):
        self.edit("joints.csv", ",,,,,,bend", ",slide,,,,,")
        a = self.convert()
        self.assertLess(a["neutral_derivative_error"]["slide"], 1e-8)

    def test_wrong_owner(self):
        self.edit("muscles.csv", "pull_ins,lever", "pull_ins,base")
        self.convert(spec=self.spec, failure="Wrong ordered attachments")

    def test_invalid_mass(self):
        self.edit("bodies.csv", "lever,0.1,", "lever,nan,")
        self.convert(failure="Invalid body data")

    def test_proxy_geometry(self):
        self.edit("bodies.csv", "lever,0.1,", "lever,0,")
        self.assertEqual(self.convert("--proxy-inertia")["status"], "proxy_kinematics")

    def test_proxy_actuation_blocked(self):
        self.edit("bodies.csv", "lever,0.1,", "lever,-1,")
        self.convert("--proxy-inertia", spec=self.spec, failure="Proxy inertias")

    def test_wrong_pulse_sign_quarantines_xml(self):
        self.spec["pulses"]["pull"] = ["bend", -1]
        self.convert(spec=self.spec, failure="reversed pulse")
        self.assertTrue((self.out / "rejected.xml").is_file())

    def test_bad_sweep(self):
        sweep = self.base / "bad.csv"
        with (EXAMPLE / "sweep.csv").open() as stream:
            rows = list(csv.DictReader(stream))
        middle = rows[len(rows) // 2]
        middle["moment_arm_m"] = str(-float(middle["moment_arm_m"]))
        with sweep.open("w", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
        a = self.convert(
            "--reference", "pull", "bend", sweep, failure="reference comparison failed"
        )
        self.assertEqual(a["comparisons"][0]["resolved_sign_reversals"], 1)

    def test_missing_pose_coordinate(self):
        path = self.base / "bad.json"
        path.write_text('[{"frame": 1, "q": {}, "lengths": {"pull": 0.1}}]')
        self.convert("--poses", path, failure="every live coordinate")

    def test_unknown_spec_option(self):
        self.convert(spec={"dampin": {}}, failure="unknown fields")

    def test_duplicate_spec_key(self):
        path = self.base / "bad.json"
        path.write_text('{"name":"a","name":"b"}')
        self.convert("--spec", path, failure="Duplicate JSON key")

    def test_cyclic_skeleton(self):
        self.edit("joints.csv", "mount,ground", "mount,lever")
        self.convert(failure="Cycle")

    def test_path_order(self):
        self.edit("muscles.csv", "pull_ins", "pull_via2")
        self.convert(failure="Check point order")

    def test_invalid_geometry(self):
        self.edit("muscles.csv", "pull_ins,lever,0.06", "pull_ins,lever,nan")
        self.convert(failure="finite values")

    def test_reuse_prohibited(self):
        self.out.mkdir()
        marker = self.out / "model.xml"
        marker.write_text("keep")
        with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit) as e:
            main(["--tables", str(self.tables), "--out", str(self.out)])
        self.assertEqual(e.exception.code, 2)
        self.assertEqual(marker.read_text(), "keep")

    def test_external_mesh_blocked(self):
        self.edit("bodies.csv", "no geometry", "../outside.obj")
        (self.base / "outside.obj").write_text("v 0 0 0")
        self.convert("--visuals", failure="Expected local")

    def test_valid_mesh(self):
        self.edit("bodies.csv", "no geometry", "demo.obj")
        (self.tables / "demo.obj").write_text(
            "mtllib ignore.mtl\nv 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\n"
            "f 1 3 2\nf 1 2 4\nf 1 4 3\nf 2 3 4\n"
        )
        self.assertEqual(self.convert("--visuals")["compiled"]["mesh_count"], 2)
        self.assertNotIn("mtllib", (self.out / "meshes/visual_0.obj").read_text())

    def test_wrap(self):
        (self.tables / "wraps.csv").write_text(
            "WRAP_name,WRAP_type,parent_body,pos_x_in_global(m),pos_y_in_global,"
            "pos_z_in_global,dimension1,target_muscles,pre_wrap_muscle_points\n"
            "guide,sphere,base,0.03,0.041,0,0.005,pull,1\n"
        )
        a = self.convert(
            spec={"assumptions": "Synthetic guide", "wrap_sides": {"guide/pull": [-0.01, -0.01, 0]}}
        )
        self.assertEqual(a["wraps"][0]["geom"], "guide")
