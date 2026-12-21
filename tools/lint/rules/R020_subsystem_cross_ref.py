"""R-020: a subsystem never uses another subsystem. Shared needs go to the system layer
(docs/claude/ARCHITECTURE.md). Why: two mechanisms wired together can't be tested or stopped alone,
and a change to one silently changes the other.

STATE verifying: proven on fixtures; the lead runs it on the real code (gate step 5) before it fails builds."""
import re

ID, SLUG, STATE, SCOPE = "R-020", "subsystem-cross-ref", "verifying", "class"
TITLE = "A subsystem never uses another subsystem"


def is_subsystem(name, c):
    return c["under"].startswith("subsystems/") and name.lower().endswith("subsystem")


def check(name, c, ctx):
    if not is_subsystem(name, c):
        return []
    out = []
    for other, oc in ctx.classes.items():
        if other != name and is_subsystem(other, oc) and re.search(r"\b%s\b" % re.escape(other), c["code"]):
            out.append("%s uses %s; subsystems don't depend on each other. Pass values into update() "
                       "or move the shared part to the system layer (ARCHITECTURE.md) [R-020]" % (name, other))
    return out
