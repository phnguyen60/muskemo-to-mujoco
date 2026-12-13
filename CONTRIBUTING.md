# Contributing

Start from a clean checkout and a Python 3.12 virtual environment.

```bash
python -m pip install -e .
python -m unittest discover -s tests -v
```

The tests build models in temporary directories and load them again with MuJoCo. No display, Blender installation or external datasets are required. For style checks install Ruff and run `ruff check .` and `ruff format --check .`.

## Report a conversion problem

Describe the operating system, package versions, command, expected result and observed result. Reduce the problem to a synthetic example based on the hinge. Explain the units, coordinate convention and sign of the expected motion. Avoid attaching raw exports, screenshots of file paths, complete audit logs or licensed third-party assets.

## Propose a change

- Include a regression test and state which behavior it protects.
- Use synthetic geometry that can be checked independently. Document all assumptions and tolerances.
- Keep the converter independent of Blender and the example generator independent of MuJoCo.
- Stage only the intended changes. Inspect `git diff --cached` and run `python scripts/check_release.py` from the checkout. This checks the Git index, including file modes and a few common patterns for private data. It cannot establish ownership or detect every sensitive value.
- New files require explicit review of the lists in `.gitignore`, `scripts/check_release.py` and, for source distributions, `MANIFEST.in`.

## Check a release

Build from a clean checkout with `python -m pip install build` and `python -m build`. Inspect both archives. Install the wheel into a fresh environment, run the test suite, then run the README example. Keep build outputs outside the Git index. The GitHub workflow runs checks only and has no publishing step.
