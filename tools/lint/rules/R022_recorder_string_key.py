"""R-022: log columns are declared once as Column constants (docs/claude/LOG_SCHEMA.md), not typed
as strings in rec.put("..."). Why: a typo creates a new column silently, and the schema page
(tools/logs/log_columns.py) can't describe a column nobody declared.

STATE verifying: all existing code uses string keys, so it is baselined first and fixed per subsystem."""
import re

ID, SLUG, STATE, SCOPE = "R-022", "recorder-string-key", "verifying", "class"
TITLE = "Log columns are Column constants, not string keys"
EXEMPT = {"FlightRecorder", "Column"}


def check(name, c, ctx):
    if name in EXEMPT:
        return []
    n = len(re.findall(r"\b(?:rec|recorder)\s*\.\s*put\s*\(\s*\"", c["code"]))
    if n:
        return ["%s logs %d column(s) by string key; declare them as Column constants [R-022]" % (name, n)]
    return []
