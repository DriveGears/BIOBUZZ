# Setting up a laptop (Claude does this; the teammate just answers questions)

Needed once per laptop. Run `python3 tools/deploy/auto_deploy.py check` first; it lists what's missing.

1. **Android Studio** installed (provides Java, the Android SDK and adb). If missing, ask the
   teammate to install it from developer.android.com and open it once (so it downloads the SDK).
2. **The repo**, in one place only:
   ```bash
   git clone https://github.com/DriveGears/BIOBUZZ.git ~/StudioProjects/BIOBUZZ
   cd ~/StudioProjects/BIOBUZZ && git switch merge-master-odometry-fusion   # competition_branch
   ```
   If they already have a copy somewhere else, don't make a second one: check that copy's
   `git status`/branch and use it, or (if it isn't a git checkout at all) ask before replacing
   it, since it may hold work that's on no branch.
3. **`local.properties`** (git-ignored): `sdk.dir=<path to Android SDK>`
   (macOS default `~/Library/Android/sdk`; Windows `C:\\Users\\<you>\\AppData\\Local\\Android\\Sdk`).
4. **Git identity**: `git config user.name` / `user.email` set to the teammate (so commits say
   who wrote them), and GitHub access to push (`gh auth login` or a credential prompt on
   first push). Ask the lead to add their GitHub account to the repo if pushing is denied.
5. **Home Wi-Fi**: ask for their normal Wi-Fi name; write `tools/deploy/deploy.local.json`:
   `{"home_ssid": "<name>"}`.
6. **Robot Wi-Fi saved**: they join `20261-RC` once from the Wi-Fi menu (password from the
   lead), then rejoin home.
7. `python3 tools/deploy/auto_deploy.py check`. On a Mac this asks once for the Mac password
   (click **Always Allow**) and caches both Wi-Fi passwords. Then `... build`.

Platform notes: macOS fully supported (built-in Wi-Fi via `networksetup`). Windows uses saved
Wi-Fi profiles via `netsh` (step 6 is required). Linux uses NetworkManager (`nmcli`).
