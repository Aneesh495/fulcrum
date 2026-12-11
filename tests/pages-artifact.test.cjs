const assert = require('node:assert/strict');
const { spawnSync } = require('node:child_process');
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const test = require('node:test');

const script = path.resolve(__dirname, '../scripts/wait-pages-artifact.sh');
const workflow = fs.readFileSync(path.resolve(__dirname, '../.github/workflows/pages.yml'), 'utf8');
const current = { name: 'github-pages-2', expired: false };
const prior = { name: 'github-pages-1', expired: false };

test('Pages retry uploads and deploys the artifact named for its own attempt', () => {
  assert.match(workflow, /PAGES_ARTIFACT: github-pages-\$\{\{ github\.run_attempt \}\}/);
  assert.match(workflow, /uses: actions\/upload-pages-artifact@[^\n]+\n        with:\n(?:          [^\n]+\n)*?          name: \$\{\{ env\.PAGES_ARTIFACT \}\}/);
  assert.match(workflow, /uses: actions\/deploy-pages@[^\n]+\n        with:\n          artifact_name: \$\{\{ env\.PAGES_ARTIFACT \}\}/);
});

function verify(items) {
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'fulcrum-pages-'));
  try {
    fs.writeFileSync(path.join(dir, 'gh'), '#!/bin/sh\nprintf "%s\\n" "$FIXTURE_JSON"\n', { mode: 0o755 });
    fs.writeFileSync(path.join(dir, 'sleep'), '#!/bin/sh\nexit 0\n', { mode: 0o755 });
    return spawnSync('bash', [script], {
      encoding: 'utf8',
      env: { ...process.env, PATH: dir + path.delimiter + process.env.PATH,
        GITHUB_REPOSITORY: 'fixture/fulcrum', GITHUB_RUN_ID: '123',
        PAGES_ARTIFACT: current.name, FIXTURE_JSON: JSON.stringify({ artifacts: items }) },
    });
  } finally {
    fs.rmSync(dir, { recursive: true, force: true });
  }
}

test('artifact check accepts the current upload even when prior attempts exist', () => {
  const result = verify([prior, current, { ...current, expired: true }]);
  assert.equal(result.status, 0, result.stderr);
});

test('artifact check does not mistake the prior attempt for the current upload', () => {
  const result = verify([prior]);
  assert.equal(result.status, 1);
  assert.match(result.stderr, /Timed out waiting for github-pages-2/);
});

test('artifact check rejects duplicate uploads for the same attempt', () => {
  const result = verify([prior, current, current]);
  assert.equal(result.status, 1);
  assert.match(result.stderr, /Multiple active artifacts named github-pages-2/);
});
