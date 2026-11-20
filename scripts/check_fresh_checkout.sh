#!/usr/bin/env bash
# Fresh-checkout acceptance: does the repository alone run the rig checks and tests?
#
#   bash scripts/check_fresh_checkout.sh            # clone HEAD (what is committed)
#   bash scripts/check_fresh_checkout.sh --worktree # what WOULD be committed: tracked +
#                                                   # untracked-but-not-ignored files
#
# In a temporary copy it:
#   1. refuses any runtime reference to Haichen's original folder or home directory
#      (/home/haichen, cap_detection/) in scripts/, launch/, config/, rig/*.example, tests/;
#   2. verifies every tracked rig asset against rig/assets/manifest.json (no cameras);
#   3. runs the whole unittest suite (python: RIG_PYTHON, default python3).
# Exit 0 only if all three pass. Nothing outside the temporary copy is touched.
set -eo pipefail

ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
mode=clone
case "${1:-}" in
  "") ;;
  --worktree) mode=worktree ;;
  -h | --help) sed -n '2,13p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 0 ;;
  *) printf 'Usage: bash scripts/check_fresh_checkout.sh [--worktree]\n' >&2; exit 2 ;;
esac
python="${RIG_PYTHON:-python3}"
git_() { git -c safe.directory='*' -C "$ROOT" "$@"; }

# A worktree created by Windows Git stores "gitdir: C:/..." in .git, which Git in WSL
# cannot follow. Translate that path and point Git at it explicitly.
if ! git_ rev-parse --git-dir >/dev/null 2>&1 && [[ -f "$ROOT/.git" ]]; then
  gitdir="$(sed -n 's/^gitdir: //p' "$ROOT/.git" | tr -d '\r')"
  if [[ "$gitdir" =~ ^([A-Za-z]):/(.*)$ ]]; then
    if command -v wslpath >/dev/null 2>&1; then
      gitdir="$(wslpath -u "$gitdir")"
    else
      drive="${BASH_REMATCH[1]}"
      gitdir="/mnt/${drive,,}/${BASH_REMATCH[2]}"
    fi
    export GIT_DIR="$gitdir" GIT_WORK_TREE="$ROOT"
  fi
fi
git_ rev-parse --git-dir >/dev/null 2>&1 \
  || { printf 'error: git cannot read the repository at %s\n' "$ROOT" >&2; exit 2; }

tmp="$(mktemp -d)"
trap 'rm -rf "$tmp"' EXIT
copy="$tmp/repo"
if [[ "$mode" == clone ]]; then
  # Clone the current branch from the shared repository (works for worktrees too).
  common="$(git_ rev-parse --path-format=absolute --git-common-dir)"
  branch="$(git_ rev-parse --abbrev-ref HEAD)"
  (unset GIT_DIR GIT_WORK_TREE; git -c safe.directory='*' clone --quiet --branch "$branch" "$common" "$copy")
  printf '== Fresh clone of %s at %s\n' "$branch" "$(git_ rev-parse --short HEAD)"
else
  mkdir -p "$copy"
  git_ ls-files -z --cached --others --exclude-standard \
    | (cd "$ROOT" && xargs -0 tar -cf - --) | tar -xf - -C "$copy"
  printf '== Copy of the working tree as it would be committed (%s files)\n' \
    "$(git_ ls-files --cached --others --exclude-standard | wc -l | tr -d ' ')"
fi
cd "$copy"

status=0
printf '\n== 1. No references to the original folder\n'
hits="$(grep -rnI -e '/home/haichen' -e 'cap_detection/' scripts launch config tests rig/*.example 2>/dev/null \
        | grep -v '^scripts/check_fresh_checkout.sh:' || true)"
if [[ -n "$hits" ]]; then
  printf '%s\nFAILED: runtime files reference the original folder.\n' "$hits"
  status=1
else
  printf 'OK\n'
fi

printf '\n== 2. Tracked assets match the manifest\n'
"$python" scripts/check_rig_assets.py --manifest rig/assets/manifest.json --skip-hardware || status=1

printf '\n== 3. Test suite\n'
"$python" -m unittest discover -s tests 2>&1 | tail -n 25
[[ "${PIPESTATUS[0]}" == 0 ]] || status=1

if ((status)); then
  printf '\nFresh-checkout acceptance FAILED.\n'
else
  printf '\nFresh-checkout acceptance passed (%s).\n' "$mode"
fi
exit "$status"
