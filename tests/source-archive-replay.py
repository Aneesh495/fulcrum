"""Exercise the documented replay export from a detached source archive."""
import io
import json
import os
from pathlib import Path
import re
import subprocess
import tarfile
import tempfile

ROOT = Path(__file__).resolve().parents[1]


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


if __name__ == "__main__":
    main()
