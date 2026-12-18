"""R-010: the team's code is Java. Why: one language everyone can read and the checks can parse."""
ID, SLUG, STATE, SCOPE = "R-010", "kotlin-file", "lint", "repo"
TITLE = "No Kotlin files in TeamCode"


def check(tracked):
    return [(t, "the team's code is Java; don't add Kotlin files [R-010]") for t in tracked
            if t.startswith("TeamCode/") and t.endswith((".kt", ".kts")) and not t.endswith("build.gradle.kts")]
