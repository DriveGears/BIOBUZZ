#!/bin/sh
# Claude Code SessionStart hook (wired in .claude/settings.json). Prints what a new chat
# needs to know so nobody has to re-explain: guardrail reminder, git state, open branches,
# the handoff note for this branch, and the last robot deploy from this laptop.
cd "${CLAUDE_PROJECT_DIR:-.}" || exit 0
echo '== BIOBUZZ session start: read CLAUDE.md and docs/claude/GUARDRAILS.md, then ask who is programming. Work on their own <name>/<topic> branch; master changes only via a lead-approved pull request. =='
git fetch -q --prune origin 2>/dev/null
# Make sure every commit on this laptop runs the team checks (also Android Studio / terminal commits).
[ "$(git config core.hooksPath)" = "tools/githooks" ] || git config core.hooksPath tools/githooks
git status -sb | head -15
echo '-- open student branches (newest first):'
git for-each-ref --sort=-committerdate refs/remotes/origin \
  --format='%(committerdate:short) %(refname:short)' | grep -v -e 'origin/HEAD' -e 'origin/master$' | head -12

branch=$(git rev-parse --abbrev-ref HEAD 2>/dev/null)
note="docs/handoff/$(echo "$branch" | tr '/' '-').md"
if [ -f "$note" ]; then
  echo "-- handoff note for $branch ($note):"
  head -40 "$note"
fi
# Handoff notes waiting on other branches (so you can offer to continue them).
others=""
for b in $(git for-each-ref --format='%(refname:short)' refs/remotes/origin | grep -v -e 'origin/HEAD' -e 'origin/master$' | head -20); do
  f=$(git ls-tree --name-only "$b" docs/handoff/ 2>/dev/null | grep '\.md$' | grep -v README | head -1)
  [ -n "$f" ] && [ "origin/$branch" != "$b" ] && others="$others $b"
done
[ -n "$others" ] && echo "-- other branches with a handoff note:$others"

python3 -I tools/claude/code_map.py --write >/dev/null 2>&1 && echo '-- code map refreshed: docs/claude/CODE_MAP.md (read it to find files and methods)'
echo '-- last robot deploy on this laptop:'
tail -n 1 logs/deploy_history.jsonl 2>/dev/null || echo 'none'
grep -h '"offline-unpushed"' logs/deploy_history.jsonl 2>/dev/null | tail -n 3
exit 0
