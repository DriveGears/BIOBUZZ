"""R-008: no sleep() in subsystems, hardware or competition TeleOp.
Why: it freezes the loop: drive, turret and the STOP response all wait."""
import re

ID, SLUG, STATE, SCOPE = "R-008", "blocking-sleep", "lint", "class"
TITLE = "No sleep() in loop code"
DIRS = ("subsystems/", "hardware/", "system/", "opmodes/competitionTeleOp/")


def check(name, c, ctx):
    if c["under"].startswith(DIRS) and re.search(r"\b(Thread\.)?sleep\s*\(", c["code"]):
        return ["%s calls sleep(); it freezes the loop (drive, turret, STOP response). Use a timer and check it each loop [R-008]" % name]
    return []
