# Uploading to the robot ("upload it")

The programmer says "upload it" (or "deploy", "put it on the robot", "push it to the robot").
They should not have to do anything else: no Wi-Fi switching, no adb, no Android Studio.
The laptop uses only its built-in Wi-Fi: it builds on home Wi-Fi, hops onto the robot's
Wi-Fi (`20261-RC`) just long enough to save logs and install, then hops back.

## Steps for Claude

1. **Safety + scope check.** Say in one line what changed and what will move. If motion
   changed: "Keep hands clear; be ready to press STOP."
2. **Build:** `python3 tools/deploy/auto_deploy.py build`. On failure, fix or undo; don't continue.
3. **Commit** the change on the student's branch (GIT_WORKFLOW.md message format, `Test: not yet tested`).
4. **Sync:** `git fetch origin && git merge origin/master` (conflicts per GIT_WORKFLOW.md),
   rebuild if anything came in, `git push` (first time `git push -u origin <branch>`).
5. **Deploy:** `python3 tools/deploy/auto_deploy.py deploy` (timeout up to 10 min). It:
   - refuses if uncommitted / unpushed / behind GitHub / missing the latest master (fix the
     cause; never bypass); a `comp-*` tag can be deployed directly at events;
   - builds, joins `20261-RC`, **saves any new hub logs to `logs/hub/`** (the previous test's
     telemetry), installs, rejoins home Wi-Fi, appends to `logs/deploy_history.jsonl`.
6. **Report** in one or two lines: success/failure, commit installed, seconds offline, new logs saved.
   The install is also recorded on the robot (`status` shows it), and the DS `Log` line shows
   `code <branch>@<commit>` on the next INIT.
7. **Start the feedback loop** (FEEDBACK.md): exact test instructions, then wait.

No internet at all (competition venue)? Commit, then `deploy --offline`; push later.

## Other commands

| Command | Does |
|---|---|
| `python3 tools/deploy/auto_deploy.py logs` | Robot Wi-Fi → save new hub logs → home Wi-Fi |
| `python3 tools/deploy/auto_deploy.py build` | Build only |
| `python3 tools/deploy/auto_deploy.py check` | Verify this laptop's setup (no Wi-Fi change) |
| `python3 tools/deploy/auto_deploy.py status` | Robot Wi-Fi → show what's installed + recent installs (stored on the robot) → home Wi-Fi |
| `python3 tools/deploy/auto_deploy.py install-release comp-<...>` | Install a competition build made by GitHub (see RELEASE.md) |
| `tools/pull_logs.sh` | Older USB-C log pull (only if wireless fails and they have a cable) |

## When it fails

| Message | Do |
|---|---|
| `Refusing to deploy: uncommitted` / `not pushed` / `isn't on GitHub yet` / `newer commit(s)` / `missing ... from master` | Follow the command it prints (GIT_WORKFLOW.md), then rerun. |
| `No home Wi-Fi set` | Ask for their normal Wi-Fi name; write `tools/deploy/deploy.local.json` (`{"home_ssid": "..."}`, see `deploy.local.example.json`). |
| `No saved Wi-Fi password for ...` | Ask them to join that network once from the Wi-Fi menu, then rejoin home. |
| macOS password pop-up | Normal on a laptop's first run: they type their Mac password and click **Always Allow**. |
| `Couldn't join 20261-RC` | Robot off, out of range, or still booting (~30–60 s after power-on). Ask them to check, then retry. |
| `Control Hub didn't answer` / `adb couldn't connect` | Hub still booting, or the Robot Controller app crashed: power-cycle the robot, wait 60 s, retry. |
| `Install failed` | Show the error. `INSTALL_FAILED_UPDATE_INCOMPATIBLE` means the hub has an app signed by another laptop; uninstall needs the lead's OK (it removes the current app). |
| `Build failed` | Fix the compile error shown; nothing was installed. |
| Wi-Fi didn't come back | The tool restarts Wi-Fi as a fallback; if still offline, tell them to pick their network in the Wi-Fi menu. |

The laptop is offline during the robot hop (~1–3 min). Warn before starting if they're in the
middle of something online.
