"""Serve the real replay UI and check seek/resume with a controlled frame clock."""

from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory
from threading import Thread


WEB = Path(__file__).resolve().parents[1] / "web"
APP_TAG = '<script src="app.js"></script>'
PROBE = """<script>
const queued = [];
window.requestAnimationFrame = callback => queued.push(callback);
const originalNow = performance.now.bind(performance);
let initialTime;
performance.now = () => initialTime ??= originalNow();

function checkReplay() {
  const seek = document.getElementById('timeline-scrubber');
  if (seek.disabled || !queued.length) {
    setTimeout(checkReplay, 10);
    return;
  }
  seek.value = '29';
  seek.dispatchEvent(new Event('input', { bubbles: true }));
  document.getElementById('btn-play').click();
  queued.shift()(initialTime);
  const first = seek.value;
  queued.shift()(initialTime + 11);
  const second = seek.value;
  const result = document.createElement('p');
  result.id = 'verification-result';
  result.textContent = 'Replay smoke: ' + first + ', ' + second;
  document.body.prepend(result);
}
document.addEventListener('DOMContentLoaded', () => setTimeout(checkReplay, 10));
</script>"""


def main(browser):
    with TemporaryDirectory(prefix="fulcrum-browser-") as directory:
        root = Path(directory)
        for name in ("app.js", "styles.css", "trajectory.json"):
            shutil.copyfile(WEB / name, root / name)
        page = (WEB / "index.html").read_text(encoding="utf-8")
        if page.count(APP_TAG) != 1:
            raise RuntimeError("The replay page must load app.js once")
        (root / "index.html").write_text(page.replace(APP_TAG, PROBE + APP_TAG), encoding="utf-8")
        handler = partial(SimpleHTTPRequestHandler, directory=root)
        with ThreadingHTTPServer(("127.0.0.1", 0), handler) as server:
            worker = Thread(target=server.serve_forever, daemon=True)
            worker.start()
            try:
                result = subprocess.run(
                    [browser, "--headless", "--no-sandbox", "--disable-gpu",
                     "--disable-background-networking", "--no-first-run",
                     f"--user-data-dir={root / 'profile'}", "--virtual-time-budget=8000",
                     "--dump-dom", f"http://127.0.0.1:{server.server_port}/"],
                    check=True, capture_output=True, text=True, timeout=30,
                )
            finally:
                server.shutdown()
                worker.join()
        expected = '<p id="verification-result">Replay smoke: 29, 30</p>'
        if expected not in result.stdout:
            marker = next(
                (line.strip() for line in result.stdout.splitlines() if '<p id="verification-result">' in line),
                "No result from the replay page",
            )
            raise SystemExit(marker)
        print("Chromium replay smoke: seek 29, resume stays 29, then advances to 30")


if __name__ == "__main__":
    main(sys.argv[1])
