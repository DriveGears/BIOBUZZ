"""R-002: OpModes in competition folders use group "Competition"; in opmodes/testing/, "Testing".
Why: the drive team picks OpModes from the Driver Station list by group."""
import re

ID, SLUG, STATE, SCOPE = "R-002", "opmode-group", "lint", "class"
TITLE = "OpMode group matches its folder"
ANN = re.compile(r'@(TeleOp|Autonomous)\s*\(((?:"(?:[^"\\]|\\.)*"|[^)"])*)\)')


def check(name, c, ctx):
    ann = ANN.search(c["code"])
    if not ann:
        return []
    g = re.search(r'group\s*=\s*"([^"]*)"', ann.group(2))
    group = g.group(1) if g else None
    under = c["under"]
    want = "Testing" if under.startswith("opmodes/testing/") else (
        "Competition" if under.startswith("opmodes/competition") else None)
    if want and group != want:
        return ['%s has group=%r; OpModes in this folder use group = "%s" [R-002]' % (name, group, want)]
    return []
