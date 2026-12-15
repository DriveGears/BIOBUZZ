# Using the shared usage limit well

The whole team shares one Claude account, so one wasteful session uses up everyone's limit.
Long chats also make Claude slower and less accurate, because it has more to keep track of.
These rules keep sessions cheap. The tool gate (`tools/claude/tool_gate.py`) blocks the worst
cases automatically and names the cheaper way; when it blocks, just use that way.

## Enforced automatically (tool gate + settings)

| Instead of | Do | Why |
|---|---|---|
| Reading a raw robot log (`logs/**.csv`, logcat) | `python3 -I tools/log_summary.py <file> --events --config`, then `--cols` / `--from` / `--to` / `--rows` | a 1,300-row CSV is ~25k tokens; its summary is ~800 |
| Exploring folders to find where something is | `docs/claude/CODE_MAP.md` (rebuilt each session): every file, OpMode name and big-file method | one 140-line map instead of many reads |
| Grabbing the newest log | `python3 -I tools/log_summary.py --list`: all runs with OpMode, duration, code version, warnings | pick the run that matches the test |
| Reading a whole file over 600 lines (e.g. `turretSubsystem.java`, 2,686 lines) | `grep -n '<method>' <file>`, then Read with offset/limit around it | you need one method, not 30k tokens |
| Reading a whole tuning report | Read with `limit=100` (current settings, open items); grep for a section | the 2026-12-11 report is 4,284 lines |
| Reading `FtcRobotController/`, `build/`, `.gradle/`, APKs | don't. It's the SDK sample app or generated output | the team never edits it |
| `gh run view --log` | `gh run view <id> --log-failed`, or pipe into `grep` | full CI logs are thousands of lines |
| `./gradlew ...` | `./gradlew -q ...` (errors still show) | hundreds of progress lines per build |
| `grep -r` | `git grep -n '<text>'` | skips build output and logs |
| `git log -p` | `git log --oneline` / `--stat`, or `-p -n 3 -- <path>` | every diff in history |
| `adb logcat` | `auto_deploy.py logs` (saves a snapshot), then grep it | streams forever |

## Habits (Claude follows these; no script can check them)

- **Don't repeat what you already have.** The session-start output already shows git status,
  branches and the last deploy. Don't re-read a file you read earlier in this chat unless it changed.
- **Read docs when their task comes up**, not all at the start. GUARDRAILS is the only one read every session.
- **Edit, don't rewrite.** Change files with small edits. In chat, show the changed lines, not whole files.
- **Short answers.** Give the result and the next step. No recap of everything that was done,
  and no restating the question.
- **Build and test once per change.** A docs-only change needs only `check_docs.py`. Don't
  rebuild "just to double check". GitHub runs everything again anyway.
- **Wait for CI once**: `gh pr checks --watch`, not repeated polling.
- **No helper agents or workflows** unless the programmer asks for them. They multiply usage.
- **Three strikes** (CLAUDE.md rule 8): guessing again after 3 failures burns usage without progress.
- **One task per chat.** After a handoff note, a merged PR, or a switch to an unrelated task, tell the
  programmer: "Start a new chat for the next task (type /clear). The handoff note carries everything over."

## For programmers

- Say "get the logs" instead of pasting logs or whole files into the chat.
- Ask one clear thing at a time: "make the turret slow down near the soft limit" beats
  "fix the turret".
- Start a new chat (`/clear`) for each new task. Nothing is lost: the repo and the handoff note
  have everything.
- In claude.ai, attach only the files the question is about. The Project knowledge holds only the
  rule files, not source dumps.
