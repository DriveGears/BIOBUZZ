"""R-004: no literal device names in hardwareMap.get; use a Specifications constant.
Why: a renamed device in the robot config must be changed in one place."""
import re

ID, SLUG, STATE, SCOPE = "R-004", "device-name", "lint", "class"
TITLE = "Device names only as Specifications constants"


def check(name, c, ctx):
    if re.search(r"\b(hardwareMap|hwMap)\s*\.\s*get\s*\(\s*\w+\.class\s*,\s*\"", c["code"]):
        return ["%s uses a literal device name; add a constant to Specifications [R-004]" % name]
    return []
