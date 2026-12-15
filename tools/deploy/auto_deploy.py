#!/usr/bin/env python3
"""
BIOBUZZ robot deploy tool (team 20261). Built-in Wi-Fi only, no cables.

  python3 tools/deploy/auto_deploy.py            # = deploy
  python3 tools/deploy/auto_deploy.py deploy     # build -> robot Wi-Fi -> save hub logs -> install -> home Wi-Fi
  python3 tools/deploy/auto_deploy.py deploy --offline   # only when GitHub is unreachable (competition venue)
  python3 tools/deploy/auto_deploy.py logs       # robot Wi-Fi -> save hub logs -> home Wi-Fi (no install)
  python3 tools/deploy/auto_deploy.py build      # build only, never touches Wi-Fi
  python3 tools/deploy/auto_deploy.py check      # check this laptop's setup, never touches Wi-Fi
  python3 tools/deploy/auto_deploy.py status     # robot Wi-Fi -> read what's installed + install history -> home Wi-Fi
  python3 tools/deploy/auto_deploy.py install-release comp-2026-12-13-bolton
                                                 # install a competition build made by GitHub (no local build)

Your internet is only down while the laptop is on the robot's Wi-Fi.

Settings:
  tools/deploy/deploy_config.json   team settings (committed)
  tools/deploy/deploy.local.json    this laptop only (git-ignored): {"home_ssid": "..."}

Guardrail: deploy refuses unless everything is committed and pushed, and your branch
already contains the latest protected main branch. The robot therefore always runs
code that everyone can see on GitHub, without dropping teammates' approved work.
(A comp-* tag can be deployed directly for competitions.)

Hub logs are mirrored into logs/hub/ (git-ignored). Each deploy/log sync is
appended to logs/deploy_history.jsonl with the git commit that was installed,
so every telemetry log can be matched to the exact code that produced it.

macOS: the first run asks once for your Mac password to read each saved Wi-Fi
password (click "Always Allow"). Passwords are then cached in your login
keychain so later runs never wait on a pop-up. Both passwords are fetched
BEFORE leaving home Wi-Fi, so a pop-up can never strand you offline.
"""

import json
import urllib.request
import os
import platform
import shutil
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
OS = platform.system()
KEYCHAIN_SERVICE = "biobuzz-deploy-wifi"


# ----------------------------- helpers --------------------------------------
def log(msg):
    print(time.strftime("[%H:%M:%S] ") + msg, flush=True)


def notify(msg):
    if OS == "Darwin":
        subprocess.run(["osascript", "-e", f'display notification "{msg}" with title "BIOBUZZ deploy"'],
                       capture_output=True)


def run(cmd, timeout=120, cwd=None, env=None):
    """Run a command, return (ok, output). Never raises."""
    try:
        r = subprocess.run(cmd, cwd=cwd, capture_output=True, text=True, timeout=timeout, env=env)
        return r.returncode == 0, (r.stdout or "") + (r.stderr or "")
    except (subprocess.TimeoutExpired, FileNotFoundError, OSError) as e:
        return False, str(e)


class Fail(Exception):
    pass


def load_config():
    cfg = json.loads((HERE / "deploy_config.json").read_text())
    local = HERE / "deploy.local.json"
    if local.exists():
        cfg.update(json.loads(local.read_text()))
    return cfg


def sdk_dir():
    props = REPO / "local.properties"
    if props.exists():
        for line in props.read_text().splitlines():
            if line.startswith("sdk.dir="):
                return Path(line.split("=", 1)[1].strip().replace("\\:", ":").replace("\\\\", "\\"))
    guess = {"Darwin": Path.home() / "Library/Android/sdk",
             "Windows": Path(os.environ.get("LOCALAPPDATA", "")) / "Android/Sdk",
             "Linux": Path.home() / "Android/Sdk"}.get(OS)
    return guess


def adb_path():
    sdk = sdk_dir()
    if sdk:
        p = sdk / "platform-tools" / ("adb.exe" if OS == "Windows" else "adb")
        if p.exists():
            return str(p)
    return shutil.which("adb")


def java_home():
    if os.environ.get("JAVA_HOME") and Path(os.environ["JAVA_HOME"]).exists():
        return os.environ["JAVA_HOME"]
    for p in {"Darwin": ["/Applications/Android Studio.app/Contents/jbr/Contents/Home"],
              "Windows": [r"C:\Program Files\Android\Android Studio\jbr"],
              "Linux": [str(Path.home() / "android-studio/jbr"), "/opt/android-studio/jbr"]}.get(OS, []):
        if Path(p).exists():
            return p
    return None


def git(*args):
    ok, out = run(["git", *args], cwd=REPO, timeout=30)
    return out.strip() if ok else ""


# ----------------------------- Wi-Fi ----------------------------------------
_pw_cache = {}


def saved_password(ssid):
    """macOS only: the Wi-Fi password already saved on this Mac, cached so we only ask once."""
    if ssid in _pw_cache:
        return _pw_cache[ssid]
    ok, out = run(["security", "find-generic-password", "-s", KEYCHAIN_SERVICE, "-a", ssid, "-w"], timeout=10)
    pw = out.strip() if ok else ""
    if not pw:
        log(f"Reading the saved password for {ssid} (macOS may ask for your Mac password: click Always Allow)...")
        ok, out = run(["security", "find-generic-password", "-D", "AirPort network password",
                       "-a", ssid, "-w", "/Library/Keychains/System.keychain"], timeout=120)
        pw = out.strip() if ok else ""
        if pw:  # cache in the login keychain, readable by `security` without a pop-up
            run(["security", "add-generic-password", "-U", "-s", KEYCHAIN_SERVICE, "-a", ssid,
                 "-w", pw, "-T", "/usr/bin/security"], timeout=10)
    _pw_cache[ssid] = pw or None
    return _pw_cache[ssid]


def join(cfg, ssid):
    if OS == "Darwin":
        pw = saved_password(ssid)
        if not pw:
            log(f"No saved password for {ssid}. Join it once from the Wi-Fi menu, then retry.")
            return False
        ok, out = run(["networksetup", "-setairportnetwork", cfg["mac_wifi_interface"], ssid, pw], timeout=45)
        ok = ok and "Error" not in out and "Could not" not in out and "Failed" not in out
    elif OS == "Windows":
        ok, out = run(["netsh", "wlan", "connect", f"name={ssid}"], timeout=45)
    elif OS == "Linux":
        ok, out = run(["nmcli", "con", "up", "id", ssid], timeout=45)
    else:
        return False
    if not ok:
        log(f"Couldn't join {ssid}: {out.strip()[:300]}")
    return ok


def go_home(cfg):
    home = cfg.get("home_ssid")
    log(f"Switching back to {home}...")
    if home and join(cfg, home):
        return True
    if OS == "Darwin":  # last resort: restart Wi-Fi and let macOS auto-join
        log("Restarting Wi-Fi so macOS reconnects on its own...")
        run(["networksetup", "-setairportpower", cfg["mac_wifi_interface"], "off"], timeout=15)
        time.sleep(2)
        run(["networksetup", "-setairportpower", cfg["mac_wifi_interface"], "on"], timeout=15)
    notify(f"Check your Wi-Fi: couldn't rejoin {home} automatically.")
    return False


def robot_reachable(cfg, seconds):
    flags = {"Windows": ["-n", "1", "-w", "1000"], "Darwin": ["-c", "1", "-t", "1"]}.get(OS, ["-c", "1", "-W", "1"])
    end = time.time() + seconds
    while True:
        ok, _ = run(["ping", *flags, cfg["robot_ip"]], timeout=3)
        if ok or time.time() >= end:
            return ok
        time.sleep(0.5)


# ----------------------------- build ----------------------------------------
def build(cfg):
    env = dict(os.environ)
    jh = java_home()
    if jh:
        env["JAVA_HOME"] = jh
    gradlew = REPO / ("gradlew.bat" if OS == "Windows" else "gradlew")
    log(f"Building {git('rev-parse', '--abbrev-ref', 'HEAD')} @ {git('rev-parse', '--short', 'HEAD')}...")
    ok, out = run([str(gradlew), "assembleDebug"], timeout=900, cwd=REPO, env=env)
    if not ok:  # no internet? use cached dependencies
        ok, out = run([str(gradlew), "assembleDebug", "--offline"], timeout=900, cwd=REPO, env=env)
    apk = REPO / cfg["apk"]
    if not ok or not apk.exists():
        print(build_errors(out))
        raise Fail("Build failed (see compiler output above). Nothing was installed.")
    log("Build OK.")
    return apk


def build_errors(out, limit=40):
    """Just the compiler errors and gradle's 'What went wrong' part, not hundreds of progress lines."""
    lines = out.splitlines()
    keep = [l for l in lines if ": error:" in l or l.startswith("e: ") or "FAILED" in l]
    if "* What went wrong:" in out:
        part = out.split("* What went wrong:", 1)[1].split("* Try:", 1)[0].strip().splitlines()
        keep += ["What went wrong:"] + part[:12]
    if not keep:
        keep = lines[-30:]
    return "\n".join(keep[:limit]) + ("\n... (%d more error lines)" % (len(keep) - limit) if len(keep) > limit else "")


# ----------------------------- robot ----------------------------------------
def adb(cfg, *args, timeout=60):
    return run([adb_path(), "-s", f"{cfg['robot_ip']}:{cfg['adb_port']}", *args], timeout=timeout)


def adb_connect(cfg):
    target = f"{cfg['robot_ip']}:{cfg['adb_port']}"
    for _ in range(3):
        ok, out = run([adb_path(), "connect", target], timeout=15)
        if ok and ("connected" in out) and "failed" not in out.lower():
            return True
        time.sleep(1)
    log("adb couldn't connect to the Control Hub: " + out.strip())
    return False


def sync_logs(cfg):
    """Copy any hub log files we don't have yet into logs/hub/, plus a logcat snapshot."""
    dest = REPO / "logs" / "hub"
    dest.mkdir(parents=True, exist_ok=True)
    ok, out = adb(cfg, "shell", "ls", cfg["hub_log_dir"], timeout=20)
    if not ok:
        log("Couldn't list hub logs: " + out.strip()[:200])
        return []
    remote = [f.strip() for f in out.split() if f.strip()]
    new = [f for f in remote if not (dest / f).exists()]
    for f in new:
        adb(cfg, "pull", f"{cfg['hub_log_dir']}/{f}", str(dest / f), timeout=120)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    ok, cat = adb(cfg, "logcat", "-d", "-t", "4000", timeout=30)
    if ok:
        (REPO / "logs" / "logcat").mkdir(parents=True, exist_ok=True)
        (REPO / "logs" / "logcat" / f"{stamp}_logcat.txt").write_text(cat)
    log(f"Hub logs: {len(new)} new file(s) saved to logs/hub/ ({len(remote)} on the hub).")
    return new


def install(cfg, apk):
    ok, out = adb(cfg, "install", "-r", str(apk), timeout=240)
    if not ok or "Success" not in out:
        log("Install failed: " + out.strip()[-500:])
        return False
    return True


ROBOT_LAST = "/sdcard/FIRST/biobuzz_last_deploy.json"
ROBOT_HISTORY = "/sdcard/FIRST/biobuzz_deploy_history.jsonl"


def record_on_robot(cfg, entry):
    """Leave the install record on the Control Hub itself, so any laptop can see what's installed."""
    tmp = REPO / "logs" / ".last_deploy.json"
    tmp.parent.mkdir(parents=True, exist_ok=True)
    tmp.write_text(json.dumps(entry))
    ok, _ = adb(cfg, "push", str(tmp), ROBOT_LAST, timeout=30)
    if ok:
        adb(cfg, "shell", f"cat {ROBOT_LAST} >> {ROBOT_HISTORY}; echo >> {ROBOT_HISTORY}", timeout=20)
    else:
        log("Note: couldn't write the install record to the robot.")


def read_robot_record(cfg):
    _, last = adb(cfg, "shell", "cat", ROBOT_LAST, timeout=20)
    _, hist = adb(cfg, "shell", "tail", "-n", "10", ROBOT_HISTORY, timeout=20)
    return last.strip(), hist.strip()


def record_history(entry):
    hist = REPO / "logs" / "deploy_history.jsonl"
    hist.parent.mkdir(parents=True, exist_ok=True)
    with hist.open("a") as f:
        f.write(json.dumps(entry) + "\n")


def on_robot(cfg, action):
    """Hop to the robot Wi-Fi, run action(), always come home."""
    started = time.time()
    already = robot_reachable(cfg, 1)
    if not already:
        log(f"Switching to {cfg['robot_ssid']}...")
        if not join(cfg, cfg["robot_ssid"]):
            go_home(cfg)
            raise Fail(f"Couldn't join {cfg['robot_ssid']}. Is the robot powered on and nearby?")
    try:
        if not robot_reachable(cfg, 25):
            raise Fail("On robot Wi-Fi but the Control Hub didn't answer (still booting?).")
        if not adb_connect(cfg):
            raise Fail("Control Hub answered but adb couldn't connect.")
        return action()
    finally:
        run([adb_path(), "disconnect", f"{cfg['robot_ip']}:{cfg['adb_port']}"], timeout=10)
        if not already:
            go_home(cfg)
            log(f"Offline for {time.time() - started:.0f}s.")


# ----------------------------- commands -------------------------------------
def preflight(cfg, needs_wifi):
    problems = []
    if not adb_path():
        problems.append("adb not found (install Android Studio / SDK platform-tools).")
    if not java_home() and not shutil.which("java"):
        problems.append("No Java found (install Android Studio, which bundles one).")
    if needs_wifi and OS != "Windows" and not cfg.get("home_ssid"):
        problems.append('No home Wi-Fi set. Create tools/deploy/deploy.local.json with {"home_ssid": "<name>"}.')
    if needs_wifi and OS == "Darwin" and not problems:
        for ssid in (cfg["robot_ssid"], cfg["home_ssid"]):  # fetch BEFORE going offline
            if not saved_password(ssid):
                problems.append(f"No saved Wi-Fi password for {ssid}: join it once from the Wi-Fi menu.")
    if problems:
        raise Fail("Setup problem:\n  - " + "\n  - ".join(problems))


def cmd_build(cfg):
    preflight(cfg, needs_wifi=False)
    build(cfg)


def cmd_check(cfg):
    preflight(cfg, needs_wifi=True)
    log(f"OK. repo={REPO} adb={adb_path()} java={java_home()} home_wifi={cfg.get('home_ssid')} "
        f"branch={git('rev-parse', '--abbrev-ref', 'HEAD')}")


def cmd_logs(cfg):
    preflight(cfg, needs_wifi=True)
    new = on_robot(cfg, lambda: sync_logs(cfg))
    record_history({"time": time.strftime("%Y-%m-%d %H:%M:%S"), "action": "logs", "new_logs": new})
    for f in new:
        print("  logs/hub/" + f)
    notify(f"Saved {len(new)} new log file(s)")


def git_guard(cfg, allow_offline):
    """Guardrail: the robot only runs code that is committed, pushed to GitHub, and built on top of
    the latest protected main branch. Returns 'pushed', 'tag' or 'offline-unpushed'; raises Fail otherwise."""
    main_branch = cfg["main_branch"]
    branch = git("rev-parse", "--abbrev-ref", "HEAD")
    dirty = [l for l in git("status", "--porcelain").splitlines() if l.strip()]
    if dirty:
        raise Fail(f"Refusing to deploy: {len(dirty)} uncommitted change(s).\n"
                   "  Commit them first (Claude does this as part of 'upload it').")
    if branch == "HEAD":  # detached: only allowed on a competition tag
        tag = git("describe", "--exact-match", "--tags", "HEAD")
        if tag.startswith("comp-"):
            return "tag"
        raise Fail("Refusing to deploy: not on a branch. Switch to your branch or check out a comp-* tag.")
    online, _ = run(["git", "fetch", "origin"], cwd=REPO, timeout=60)
    if not online:
        if not allow_offline:
            raise Fail("Refusing to deploy: can't reach GitHub to check the code is up to date.\n"
                       "  If there's truly no internet (e.g. at a competition), rerun with --offline\n"
                       "  and push as soon as you're back online.")
        log("WARNING: offline deploy. This code is NOT checked against GitHub; push it as soon as possible.")
        return "offline-unpushed"
    if not git("rev-parse", "--verify", "--quiet", f"origin/{branch}"):
        raise Fail(f"Refusing to deploy: branch '{branch}' isn't on GitHub yet.\n"
                   f"  Run: git push -u origin {branch}   (then retry).")
    ahead = git("rev-list", "--count", f"origin/{branch}..HEAD")
    behind = git("rev-list", "--count", f"HEAD..origin/{branch}")
    if behind not in ("", "0"):
        raise Fail(f"Refusing to deploy: {behind} newer commit(s) on GitHub's '{branch}'.\n"
                   "  Run: git pull   (then retry).")
    if ahead not in ("", "0"):
        raise Fail(f"Refusing to deploy: {ahead} commit(s) not pushed yet.\n"
                   "  Run: git push   (then retry) so the robot matches GitHub.")
    missing = git("rev-list", "--count", f"HEAD..origin/{main_branch}")
    if missing not in ("", "0"):
        raise Fail(f"Refusing to deploy: your branch is missing {missing} newer commit(s) from {main_branch}.\n"
                   f"  Run: git merge origin/{main_branch}, build, git push   (then retry),\n"
                   "  so testing your change doesn't remove teammates' approved work from the robot.")
    return "pushed"


def cmd_deploy(cfg):
    preflight(cfg, needs_wifi=True)
    sync = git_guard(cfg, allow_offline="--offline" in sys.argv)
    apk = build(cfg)
    commit, branch = git("rev-parse", "--short", "HEAD"), git("rev-parse", "--abbrev-ref", "HEAD")

    entry = {"time": time.strftime("%Y-%m-%d %H:%M:%S"), "action": "deploy", "branch": branch,
             "commit": commit, "github": sync, "laptop": platform.node(),
             "git_user": git("config", "user.name")}

    def action():
        new = sync_logs(cfg)  # save the previous test's telemetry before replacing the code
        log("Installing...")
        ok = install(cfg, apk)
        if ok:
            record_on_robot(cfg, entry)
        return ok, new

    ok, new = on_robot(cfg, action)
    record_history(dict(entry, ok=ok, new_logs=new))
    if not ok:
        raise Fail("Install failed.")
    log(f"Upload done ✅  ({branch} @ {commit}{'  NOT CHECKED AGAINST GITHUB' if sync == 'offline-unpushed' else ''})")
    notify("Upload done ✅")


def cmd_status(cfg):
    preflight(cfg, needs_wifi=True)
    last, hist = on_robot(cfg, lambda: read_robot_record(cfg))
    print("\nInstalled on the robot now:\n  " + (last or "(no install record on the robot yet)"))
    if hist:
        print("Recent installs (oldest first):")
        for line in hist.splitlines():
            if line.strip():
                print("  " + line.strip())


def cmd_install_release(cfg):
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    if len(args) < 2 or not args[1].startswith("comp-"):
        raise Fail("Usage: auto_deploy.py install-release comp-<date>-<event>")
    tag = args[1]
    preflight(cfg, needs_wifi=True)
    dest = REPO / "logs" / "releases" / f"TeamCode-{tag}.apk"
    if not dest.exists():
        url = f"https://github.com/{cfg['github_repo']}/releases/download/{tag}/TeamCode-{tag}.apk"
        log(f"Downloading {tag} from GitHub...")
        dest.parent.mkdir(parents=True, exist_ok=True)
        try:
            urllib.request.urlretrieve(url, dest)
        except Exception as e:
            raise Fail(f"Couldn't download {url}: {e}\n  Does the release exist? (GitHub Actions makes one for each comp-* tag.)")
    entry = {"time": time.strftime("%Y-%m-%d %H:%M:%S"), "action": "install-release", "tag": tag,
             "laptop": platform.node(), "git_user": git("config", "user.name")}

    def action():
        new = sync_logs(cfg)
        log(f"Installing release {tag}...")
        ok = install(cfg, dest)
        if ok:
            record_on_robot(cfg, entry)
        return ok, new

    ok, new = on_robot(cfg, action)
    record_history(dict(entry, ok=ok, new_logs=new))
    if not ok:
        raise Fail("Install failed.")
    log(f"Release {tag} installed ✅")
    notify(f"Release {tag} installed ✅")


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    command = args[0] if args else "deploy"
    commands = {"deploy": cmd_deploy, "logs": cmd_logs, "build": cmd_build, "check": cmd_check,
                "status": cmd_status, "install-release": cmd_install_release}
    if command not in commands:
        sys.exit(__doc__)
    cfg = load_config()
    try:
        commands[command](cfg)
    except Fail as e:
        log(str(e))
        notify(str(e).splitlines()[0])
        sys.exit(1)
    except KeyboardInterrupt:  # on_robot() has already switched back to home Wi-Fi
        log("Cancelled.")
        sys.exit(130)


if __name__ == "__main__":
    main()
