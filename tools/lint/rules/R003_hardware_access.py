"""R-003: only hardware/ (and PedroPathing/) read hardwareMap. Everything else gets devices from Hardware.
Why: one owner for directions, modes and bulk reads; a second hardwareMap.get skips all of that."""
import re

ID, SLUG, STATE, SCOPE = "R-003", "hardware-access", "lint", "class"
TITLE = "hardwareMap is read only in hardware/ (system layer)"


def check(name, c, ctx):
    u = c["under"]
    if u.startswith("hardware/") or u.startswith("PedroPathing/") or u.startswith("system/"):
        return []
    if re.search(r"\b(hardwareMap|hwMap)\s*\.\s*(get|getAll|tryGet)\s*\(", c["code"]):
        return ["%s reads hardwareMap directly; get devices through Hardware [R-003]" % name]
    return []
