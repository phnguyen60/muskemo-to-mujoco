"""Check staged Git blobs against the reviewed file list before committing.

Run from the root of the checkout. This is a guardrail, not a substitute for
reviewing changes to allowed files or obtaining permission to distribute them.
"""

import re
import subprocess
import sys

ALLOWED = set(
    """
.gitattributes .gitignore .github/workflows/ci.yml
LICENSE MANIFEST.in pyproject.toml README.md CHANGELOG.md CONTRIBUTING.md
docs/format.md docs/hinge.svg
examples/hinge/reference.py examples/hinge/poses.json examples/hinge/spec.json
examples/hinge/sweep.csv examples/hinge/tables/bodies.csv
examples/hinge/tables/joints.csv examples/hinge/tables/muscles.csv
scripts/check_release.py tests/test_conversion.py
src/muskemo_to_mujoco/__init__.py src/muskemo_to_mujoco/__main__.py
src/muskemo_to_mujoco/build.py src/muskemo_to_mujoco/checks.py
src/muskemo_to_mujoco/cli.py src/muskemo_to_mujoco/poses.py
src/muskemo_to_mujoco/source.py
""".split()
)

SENSITIVE = re.compile(
    r"(?i)/(?:users|home|private/var|mnt|volumes)/|[a-z]:[\\/]users[\\/]|"
    r"-----BEGIN [\w ]*PRIVATE KEY-----|(?:gh[pousr]_|github_pat_|sk-)[\w-]{20,}|"
    r"\b[\w.+-]+@[\w.-]+\.[a-z]{2,}\b"
)


def git(*args):
    return subprocess.check_output(["git", *args])


def main():
    files = set()
    errors = []
    for entry in git("ls-files", "--stage", "-z").split(b"\0"):
        if not entry:
            continue
        metadata, path = entry.decode().split("\t", 1)
        mode, oid, stage = metadata.split()
        files.add(path)
        if path not in ALLOWED or mode != "100644" or stage != "0":
            errors.append(f"Unreviewed path, mode or conflict in {path!r}")
            continue
        content = git("cat-file", "blob", oid)
        if len(content) > 100_000 or b"\0" in content:
            errors.append(f"Large or binary file in {path}")
            continue
        if SENSITIVE.search(content.decode("utf-8")):
            errors.append(f"Possible local path, email or credential in {path}")
    if ALLOWED - files:
        errors.append(f"Missing files {sorted(ALLOWED - files)}")
    if errors:
        print(*errors, sep="\n", file=sys.stderr)
        return 1
    print(f"Checked {len(files)} staged text files.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
