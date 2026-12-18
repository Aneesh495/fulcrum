"""Serve the real replay UI and check seek/resume with a controlled frame clock."""

from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import json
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
  const start = document.getElementById('scrubber-time-start').textContent;
  result.textContent = 'Replay smoke: ' + first + ', ' + second + ', start ' + start;
  document.body.prepend(result);
}
document.addEventListener('DOMContentLoaded', () => setTimeout(checkReplay, 10));
</script>"""



FALLBACK_PROBE = """<script>
const queued = [];
window.requestAnimationFrame = callback => queued.push(callback);
document.addEventListener('DOMContentLoaded', function checkFallback() {
  const play = document.getElementById('btn-play');
  if (play.disabled || !queued.length) {
    setTimeout(checkFallback, 10);
    return;
  }
  const seek = document.getElementById('timeline-scrubber');
  const scenario = document.getElementById('scenario-select');
  if (!seek.disabled) {
    seek.value = '29';
    try { seek.dispatchEvent(new Event('input', { bubbles: true })); } catch {}
  }
  play.click();
  try {
    queued.shift()(performance.now());
    const result = document.createElement('p');
    result.id = 'verification-result';
    result.textContent = 'Recording fallback: ' + scenario.value + ', ' + seek.disabled
      + ', ' + (queued.length > 0);
    document.body.prepend(result);
  } catch (error) {
    const result = document.createElement('p');
    result.id = 'verification-result';
    result.textContent = 'Replay broke: ' + error.message;
    document.body.prepend(result);
  }
});
</script>"""


LONG_PROBE = """<script>
const originalFetch = window.fetch.bind(window);
window.fetch = async (...args) => {
  const response = await originalFetch(...args);
  const recording = await response.json();
  recording.frames = Array(131072).fill(recording.frames[0]);
  return { ok: response.ok, json: async () => recording };
};
const queued = [];
window.requestAnimationFrame = callback => queued.push(callback);
document.addEventListener('DOMContentLoaded', function checkLongReplay() {
  const seek = document.getElementById('timeline-scrubber');
  if (seek.disabled || !queued.length) {
    setTimeout(checkLongReplay, 10);
    return;
  }
  seek.value = seek.max;
  seek.dispatchEvent(new Event('input', { bubbles: true }));
  let marker;
  try {
    queued.shift()(performance.now());
    marker = 'Long recording: ' + seek.value + ', ' + (queued.length > 0);
  } catch (error) {
    marker = 'Long recording failed: ' + error.name;
  }
  const result = document.createElement('p');
  result.id = 'verification-result';
  result.textContent = marker;
  document.body.prepend(result);
});
</script>"""


def run_journey(browser, corrupt, long_recording=False):

    with TemporaryDirectory(prefix="fulcrum-browser-") as directory:
        root = Path(directory)
        for name in ("app.js", "styles.css", "trajectory.json"):
            shutil.copyfile(WEB / name, root / name)
        if corrupt:
            fixture = root / "trajectory.json"
            recording = json.loads(fixture.read_text(encoding="utf-8"))
            recording["frames"][29]["links"] = None
            fixture.write_text(json.dumps(recording), encoding="utf-8")
        probe = LONG_PROBE if long_recording else FALLBACK_PROBE if corrupt else PROBE
        page = (WEB / "index.html").read_text(encoding="utf-8")
        if page.count(APP_TAG) != 1:
            raise RuntimeError("The replay page must load app.js once")
        (root / "index.html").write_text(page.replace(APP_TAG, probe + APP_TAG), encoding="utf-8")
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
        marker = ("Recording fallback: double_pendulum, true, true" if corrupt
                  else "Replay smoke: 29, 30, start 0.01s")
        if long_recording:
            marker = "Long recording: 131071, true"
        expected = f'<p id="verification-result">{marker}</p>'
        if expected not in result.stdout:
            marker = next(
                (line.strip() for line in result.stdout.splitlines() if '<p id="verification-result">' in line),
                "No result from the replay page",
            )
            raise SystemExit(marker)
        print(f"Chromium: {marker}")


if __name__ == "__main__":
    run_journey(sys.argv[1], corrupt=False)
    run_journey(sys.argv[1], corrupt=True)
    run_journey(sys.argv[1], corrupt=False, long_recording=True)
