"""R-001: every enabled OpMode records telemetry with FlightRecorder (itself or a base class).
Why: tuning from memory doesn't converge; a run with no log can't prove anything (ADR 0002)."""
import re

ID, SLUG, STATE, SCOPE = "R-001", "opmode-recorder", "lint", "class"
TITLE = "Every enabled OpMode records with FlightRecorder"
ANN = re.compile(r'@(TeleOp|Autonomous)\s*\(((?:"(?:[^"\\]|\\.)*"|[^)"])*)\)')


def check(name, c, ctx):
    if ANN.search(c["code"]) and not re.search(r"@Disabled\b", c["code"]) and not ctx.records(name):
        return ["%s doesn't record telemetry (FlightRecorder) itself or via its base class [R-001]" % name]
    return []
