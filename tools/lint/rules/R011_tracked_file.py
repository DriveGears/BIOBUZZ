"""R-011: logs, APKs and personal settings are never committed. Why: they bloat the repo and leak laptop settings."""
ID, SLUG, STATE, SCOPE = "R-011", "tracked-file", "lint", "repo"
TITLE = "No logs, APKs or local settings in git"


def check(tracked):
    return [(t, "this file must not be committed (git rm --cached it) [R-011]") for t in tracked
            if t.startswith("logs/") or t.endswith(".apk") or t.endswith("local.properties")
            or t.endswith("deploy.local.json") or t.endswith(".hprof")]
