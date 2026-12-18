"""R-006: no extra threads. Why: they keep running after STOP and race the main loop."""
import re

ID, SLUG, STATE, SCOPE = "R-006", "new-thread", "lint", "class"
TITLE = "No extra threads"


def check(name, c, ctx):
    if re.search(r"\bnew\s+Thread\s*\(|\bExecutors\s*\.", c["code"]):
        return ["%s starts its own thread; extra threads keep running after STOP and race the main loop [R-006]" % name]
    return []
