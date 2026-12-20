"""Exercise the documented replay export from a detached source archive."""
import csv
import io
import json
import math
import os
from pathlib import Path
import re
import subprocess
import tarfile
import tempfile

ROOT = Path(__file__).resolve().parents[1]


def verify_pendulum(repo, lua="lua"):
    env = os.environ.copy()
    env["LUA_PATH"] = "src/?.lua;src/?/init.lua;;"
    trajectory = repo / "examples" / "double_pendulum_trajectory.csv"
    trajectory.unlink(missing_ok=True)
    subprocess.run([lua, "examples/02_double_pendulum.lua"], cwd=repo,
                   env=env, check=True, stdout=subprocess.DEVNULL)
    with trajectory.open(newline="") as file:
        rows = list(csv.DictReader(file))
    if len(rows) != 1000 or abs(float(rows[-1]["time"]) - 2.0) > 1e-9:
        raise AssertionError("Double pendulum did not export 1000 samples through 2 s")

    # Energy of the demo's two unit-mass, unit-length rods.
    g = 9.81
    initial = -g * (1.5 * math.cos(2.1) + 0.5 * math.cos(0.5))
    max_error = 0.0
    for row in rows:
        a, b, w1, w2, reported = (float(row[key]) for key in
                                  ("theta1", "theta2", "omega1", "omega2", "energy"))
        v = w1 + w2
        kinetic = 0.5 * (4 / 3 * w1**2 + v**2 / 3 + math.cos(b) * w1 * v)
        reference = kinetic - g * (1.5 * math.cos(a) + 0.5 * math.cos(a + b))
        if not math.isfinite(reported) or not math.isfinite(reference):
            raise AssertionError("Double-pendulum replay contains non-finite energy")
        if abs(reported - reference) > 2e-5:
            raise AssertionError(f"Reported and reference energy disagree: {reported} vs {reference}")
        max_error = max(max_error, abs(reported - initial))
    # The measured 2 ms solver error is <4e-7 J. Allow CSV rounding and
    # runtime differences without permitting the old order-one drift.
    if max_error > 2e-5:
        raise AssertionError(f"Double-pendulum replay energy drift was {max_error:.6g} J")
    print(f"Detached archive: 1000 pendulum samples, max energy error {max_error:.6g} J")


def main():
    archive = subprocess.check_output(["git", "archive", "HEAD"], cwd=ROOT)
    with tempfile.TemporaryDirectory(prefix="fulcrum-source-replay-") as work:
        with tarfile.open(fileobj=io.BytesIO(archive)) as tar:
            tar.extractall(work, filter="data")
        repo = Path(work)
        readme = (repo / "README.md").read_text()
        command = re.search(r"^# 8\. Web Visualizer Export[^\n]*\n([^\n]+)$", readme, re.M)
        if not command:
            raise AssertionError("README has no documented replay export command")
        args = command[1].split()
        if args not in (["make", "web-recording"], ["lua", "examples/08_web_visualizer_export.lua"]):
            raise AssertionError(f"Unexpected documented replay export command: {args}")
        assets = [repo / "web" / path for path in ("index.html", "app.js", "styles.css")]
        for asset in assets:
            if not asset.is_file():
                raise AssertionError(f"Source archive omits {asset.relative_to(repo)}")
        recording = repo / "web" / "trajectory.json"
        recording.unlink(missing_ok=True)
        env = os.environ.copy()
        env.pop("LUA_PATH", None)
        subprocess.run(args, cwd=repo, env=env, check=True)
        data = json.loads(recording.read_text())
        frames = data["frames"]
        if len(frames) != 200 or frames[-1]["time"] <= frames[0]["time"]:
            raise AssertionError("Export did not produce the documented 200-frame replay")
        print("Detached archive: documented command regenerated all 200 frames")
        verify_pendulum(repo)


if __name__ == "__main__":
    main()
