"""R-007: no empty catch blocks. Why: they hide the failure the log was supposed to show."""
import re

ID, SLUG, STATE, SCOPE = "R-007", "empty-catch", "lint", "class"
TITLE = "No empty catch blocks"


def check(name, c, ctx):
    if re.search(r"\bcatch\s*\([^)]*\)\s*\{\s*\}", c["code"]):
        return ["%s has an empty catch block that hides failures; log it with recorder.event(...) or rethrow [R-007]" % name]
    return []
