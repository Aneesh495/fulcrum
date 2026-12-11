#!/usr/bin/env bash
set -euo pipefail
: "${GITHUB_REPOSITORY:?GITHUB_REPOSITORY must be set}"
: "${GITHUB_RUN_ID:?GITHUB_RUN_ID must be set}"
: "${PAGES_ARTIFACT:?PAGES_ARTIFACT must be set}"

for ((attempt=1; attempt<=12; attempt++)); do
  if artifacts=$(gh api "repos/$GITHUB_REPOSITORY/actions/runs/$GITHUB_RUN_ID/artifacts?per_page=100" --paginate); then
    count=$(jq -s --arg name "$PAGES_ARTIFACT" \
      '[.[].artifacts[] | select(.name == $name and .expired == false)] | length' <<<"$artifacts")
    case "$count" in
      1) exit 0 ;;
      0) ;;
      *) echo "Multiple active artifacts named $PAGES_ARTIFACT" >&2; exit 1 ;;
    esac
  fi
  if ((attempt < 12)); then sleep 5; fi
done
echo "Timed out waiting for $PAGES_ARTIFACT in run $GITHUB_RUN_ID" >&2
exit 1
