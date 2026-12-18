"""R-005: no while(true) / for(;;). Why: a loop that never checks STOP can't be stopped from the Driver Station."""
import re

ID, SLUG, STATE, SCOPE = "R-005", "infinite-loop", "lint", "class"
TITLE = "No loops that ignore STOP"


def check(name, c, ctx):
    if re.search(r"\bwhile\s*\(\s*true\s*\)|\bfor\s*\(\s*;\s*;\s*\)", c["code"]):
        return ["%s has a loop that never checks for STOP; use while (opModeIsActive()) or a loop that ends [R-005]" % name]
    return []
