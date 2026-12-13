# MuSkeMo to MuJoCo

Convert [MuSkeMo](https://github.com/PashavanBijlert/MuSkeMo) component tables into a MuJoCo XML model (MJCF). Check whether tendon lengths, attachment positions and signed moment arms survive the transfer.

**Version 0.1.0 · Alpha**

The converter runs in Python without Blender. It reads global construction-pose tables and uses the MuJoCo engine to compile and step each model. This is an independent project.

![Synthetic hinge showing a 60 mm lever, 80 mm anchor height, 100 mm cable and positive 48 mm moment arm](docs/hinge.svg)

## Try the synthetic hinge

From the repository root, use Python 3.12 and a fresh output directory. The package pins MuJoCo 3.4.0 for reproducibility.

```bash
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install .
muskemo-to-mujoco --tables examples/hinge/tables \
  --spec examples/hinge/spec.json \
  --reference pull bend examples/hinge/sweep.csv \
  --poses examples/hinge/poses.json --out runs/hinge
```

On Windows, activate with `.venv\Scripts\Activate.ps1` in PowerShell and run the converter command on one line. You can also invoke the CLI with `python -m muskemo_to_mujoco`.

Expect `tested_actuation`, two bodies, one hinge, one tendon and one actuator. Open `runs/hinge/rest.csv` to check the neutral length of **0.100 m** and signed moment arm of **+0.048 m**. In `audit.json`, check the 41 sweep samples, five poses and positive response to an isolated control pulse.

The reference is independent of MuJoCo. For lever radius *r* and anchor height *h*, the cable length is √(r² + h² − 2rh sin q). The signed arm is rh cos(q) / L. [Regenerate the reference](examples/hinge/reference.py) with Python's standard library.

## Convert your own tables

1. Export one construction pose from MuSkeMo in global coordinates and SI units. Keep the original export outside this checkout. The [format guide](docs/format.md) lists supported fields, conventions and limitations.
2. Start with geometry. Set the two paths below to your export and a new output directory.

   ```bash
   muskemo-to-mujoco --tables ../tables --out ../run-01
   ```

3. Inspect the source counts, warnings, coordinate directions and path owners in `audit.json`. Use `--reference` for independent hinge sweeps and `--poses` for combined motion. Without these inputs the converter runs only internal consistency checks.
4. Add forces only when you can justify the parameters and expected direction. See the [synthetic spec](examples/hinge/spec.json) for the required assumptions and pulse test.

| Output | What to check |
| --- | --- |
| `model.xml` and optional `meshes/` | Load together after a successful run |
| `audit.json` | Status, input hashes, assumptions, warnings, checks and failures |
| `rest.csv`, `probes.csv` | Path lengths and signed derivatives near rest |
| `comparison-N.csv` | Sweep reference, exact MuJoCo derivative and sampled gradient |
| `pose-errors.csv` | Distance error for each supplied landmark or path |

A conversion failure returns a nonzero exit code. Any generated model becomes `rejected.xml`. Fix the cause and choose another output directory. Existing directories are never reused.

## Scope and data handling

The converter supports tree structures, fixed bases, slides, hinges, fixed via points and sphere or cylinder wraps. The default environment has zero gravity and no collision response. A passing check establishes numerical agreement within the tested scope. It cannot establish biological accuracy, force calibration or stability outside the tested motion.

All example data are synthetic. The converter runs locally. **Treat outputs as private whenever inputs are private.** XML and meshes reproduce geometry. Audits include filenames, model labels, settings and evidence text. Error messages can include paths. Review these files before sharing.

[Format and validation](docs/format.md) · [Contributing](CONTRIBUTING.md) · [Release notes](CHANGELOG.md) · [MIT license](LICENSE)
