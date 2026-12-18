"""R-009: every *Subsystem has logTo() and configSnapshot(). Why: new behaviour must show up in the log."""
import re

ID, SLUG, STATE, SCOPE = "R-009", "subsystem-api", "lint", "class"
TITLE = "Subsystems expose logTo() and configSnapshot()"


def check(name, c, ctx):
    out = []
    if c["under"].startswith("subsystems/") and name.lower().endswith("subsystem"):
        for method in ("logTo", "configSnapshot"):
            if not re.search(r"\b%s\s*\(" % method, c["code"]):
                out.append("%s is missing %s() [R-009]" % (name, method))
    return out
