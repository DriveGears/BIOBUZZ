#!/bin/bash
# Rebuild the two hand-off exports from master, so they never go stale:
#   <out>/BIOBUZZ_Claude_Project/      files to upload to the claude.ai Project + instructions to paste
#   <out>/BIOBUZZ_Safeguards_For_AI_Review.md   every rule/check/enforcement file in one file for review
# Usage: bash tools/claude/export_for_review.sh [output folder, default ~/Desktop]
# Run after any change to CLAUDE.md, docs/claude/, .claude/, tools/ci/, tools/lint/, tools/verify/ or tools/claude/ is merged.
set -e
cd "$(git rev-parse --show-toplevel)"
OUT="${1:-$HOME/Desktop}"
REF=master
git fetch -q origin "$REF" 2>/dev/null && REF=origin/master || true
SHA=$(git rev-parse --short "$REF")

# 1. claude.ai Project upload folder
P="$OUT/BIOBUZZ_Claude_Project"
rm -rf "$P"; mkdir -p "$P/upload_these"
git show "$REF:CLAUDE.md" > "$P/upload_these/CLAUDE.md"
git ls-tree --name-only "$REF" docs/claude/ | grep '\.md$' | while IFS= read -r f; do
  git show "$REF:$f" > "$P/upload_these/$(basename "$f")"
done
report=$(git ls-tree --name-only "$REF" tools/ | grep 'TUNING_REPORT_.*\.md$' | sort | tail -1)
[ -n "$report" ] && git show "$REF:$report" | head -100 > "$P/upload_these/$(basename "$report" .md)_SUMMARY.md"
git show "$REF:docs/claude/claude-ai-project/PROJECT_INSTRUCTIONS.md" | awk 'f;/^---$/{f=1}' > "$P/paste_into_instructions.txt"

# 2. Single-file review bundle
O="$OUT/BIOBUZZ_Safeguards_For_AI_Review.md"
FILES=()
while IFS= read -r x; do FILES+=("$x"); done < <(git ls-tree -r --name-only "$REF" -- CLAUDE.md docs/claude docs/decisions .claude tools/claude tools/ci tools/lint tools/verify tools/logs tools/factory tools/githooks .github tools/deploy/auto_deploy.py tools/log_summary.py TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Column.java)
{
cat <<EOF
# BIOBUZZ (FTC 20261) — AI safeguards, full source for review

Every rule, check and enforcement script that controls how students use Claude on the BIOBUZZ
robot code, exactly as on \`master\` of github.com/DriveGears/BIOBUZZ (commit $SHA, $(date +%Y-%m-%d)).
The robot code itself is not included.

How it fits together:
- \`CLAUDE.md\` + \`docs/claude/*\`: the rules Claude loads in every session (written layer).
- \`.claude/settings.json\`: Claude Code permissions (allow / ask / deny) and hooks: \`tools/claude/session_start.sh\`
  (context at session start; installs the git hook) and \`tools/claude/tool_gate.py\` (checks every Bash/Read/Write/Edit
  before it runs: guardrails + token budget).
- \`tools/githooks/pre-commit\`: the same fast checks for commits made outside Claude.
- \`tools/ci/*\` + \`.github/workflows/build.yml\`: checks on every push: conventions, locked values and safeguard
  settings (\`protected_values.json\`), docs, unit tests, build. Branch protection on master requires that check plus
  approval by the code owner (\`.github/CODEOWNERS\`); squash-only merges; no force pushes.
- \`.claude/skills/*\`: step-by-step procedures (upload, logs, approval, undo, handoff, status).
- \`tools/lint/*\`: one file per lint rule with bad/good fixtures (IDs in \`docs/claude/RULES.md\`). \`tools/verify/*\`: proof
  checker and acceptance criteria. \`tools/logs/*\`: run index and log-column schema. \`tools/factory/*\`: which files are
  shared by every team (factory) vs this team's own, and the sync from the template.

Files (${#FILES[@]}):
EOF
for f in "${FILES[@]}"; do echo "- $f"; done
for f in "${FILES[@]}"; do
  case "${f##*.}" in py) l=python;; sh) l=bash;; json) l=json;; yml|yaml) l=yaml;; md) l=markdown;; *) l=text;; esac
  printf '\n---\n\n## `%s`\n\n````%s\n' "$f" "$l"; git show "$REF:$f"; printf '\n````\n'
done
} > "$O"
echo "claude.ai upload folder: $P ($(ls "$P/upload_these" | wc -l | tr -d ' ') files)"
echo "review bundle:           $O (${#FILES[@]} files, commit $SHA)"
