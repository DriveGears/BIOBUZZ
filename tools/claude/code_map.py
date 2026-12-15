#!/usr/bin/env python3
"""Generate docs/claude/CODE_MAP.md: where everything is, so Claude can jump straight to the
right file and method instead of exploring (which costs the team's shared usage).

  python3 -I tools/claude/code_map.py            print the map
  python3 -I tools/claude/code_map.py --write    update docs/claude/CODE_MAP.md
  python3 -I tools/claude/code_map.py --check    exit 1 if the file is out of date (docs check runs this)

The map is generated from the code at every session start (tools/claude/session_start.sh) and is
git-ignored: never committed, so it's always current and two branches can't conflict over it.
No line numbers for methods (they change on every edit); grep -n the method name, then read around it.
"""
import os
import re
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SRC = "TeamCode/src/main/java/org/firstinspires/ftc/teamcode/"
TEST = "TeamCode/src/test/java/org/firstinspires/ftc/teamcode/"
OUT = os.path.join(ROOT, "docs", "claude", "CODE_MAP.md")
METHODS_ABOVE = 300      # list methods for files longer than this
SUMMARY_LEN = 110

FOLDER_PURPOSE = {
    "hardware": "device names (Specifications) and the one place hardware is created (Hardware)",
    "subsystems": "one class per mechanism, plus the FlightRecorder logger",
    "opmodes/competitionTeleOp": "driver-controlled programs used at matches",
    "opmodes/competitionAutoOp": "autonomous programs used at matches",
    "opmodes/testing": "test and tuning programs (Driver Station group \"Testing\")",
    "PedroPathing": "path-following setup and tuners (protected; library-style code)",
    "": "shared helpers",
}


def tracked(prefix):
    out = subprocess.run(["git", "ls-files", prefix], cwd=ROOT, capture_output=True, text=True).stdout
    return sorted(l for l in out.splitlines() if l)


def first_sentence(doc):
    doc = re.sub(r"^\s*\*\s?", "", doc, flags=re.M)
    doc = re.sub(r"\{@\w+\s+([^}]*)\}", r"\1", doc)
    doc = re.sub(r"<[^>]+>", "", doc)
    doc = " ".join(l.strip() for l in doc.splitlines() if l.strip() and not l.strip().startswith("@"))
    m = re.match(r"(.+?[.!?])(\s|$)", doc)
    s = (m.group(1) if m else doc).strip()
    return s if len(s) <= SUMMARY_LEN else s[:SUMMARY_LEN - 1].rstrip() + "…"


def class_info(code):
    m = re.search(r"(/\*\*((?:(?!\*/).)*)\*/\s*)?((?:@\w+(?:\([^)]*\))?\s*)*)"
                  r"(?:public\s+|abstract\s+|final\s+)*(class|interface|enum)\s+(\w+)"
                  r"(?:\s*<[^>{]*>)?(?:\s+extends\s+(\w+))?", code, re.S)
    if not m:
        return None, None, ""
    return m.group(5), m.group(6), first_sentence(m.group(2)) if m.group(2) else ""


def opmode_info(code):
    live = re.search(r'^\s*@(TeleOp|Autonomous)\s*\(((?:"(?:[^"\\]|\\.)*"|[^)"])*)\)', code, re.M)
    if not live:
        if re.search(r'^\s*//\s*@(TeleOp|Autonomous)\b', code, re.M):
            return "commented out (not on the Driver Station)"
        return None
    name = re.search(r'name\s*=\s*"([^"]*)"', live.group(2))
    group = re.search(r'group\s*=\s*"([^"]*)"', live.group(2))
    disabled = re.search(r"^\s*@Disabled\b", code, re.M) is not None
    s = '%s "%s"' % (live.group(1), name.group(1) if name else "?")
    if group:
        s += " · group %s" % group.group(1)
    return s + (" · DISABLED" if disabled else "")


METHOD = re.compile(
    r"(/\*\*((?:(?!\*/).)*)\*/\s*)?(?:@\w+(?:\([^)]*\))?\s*)*"
    r"^[ \t]{4}((?:public|protected|private|static|final|synchronized|abstract)\s+)*"
    r"(?:<[^>]+>\s+)?[\w.<>\[\], ?]+\s+(\w+)\s*\([^;{)]*\)\s*(?:throws\s+[\w., ]+)?\s*\{",
    re.S | re.M)


def methods(code):
    out = []
    for m in METHOD.finditer(code):
        name = m.group(4)
        if name in ("if", "for", "while", "switch", "catch", "return", "new", "else"):
            continue
        mods = m.group(3) or ""
        vis = "private " if "private" in mods else ""
        doc = first_sentence(m.group(2)) if m.group(2) else ""
        out.append((vis + name, doc))
    return out


def folder_of(path):
    rel = path[len(SRC):]
    parts = rel.split("/")
    if parts[0] == "opmodes" and len(parts) > 2:
        return "opmodes/" + parts[1]
    return parts[0] if len(parts) > 1 else ""


def build():
    lines = ["# Code map (generated: do not edit by hand)", "",
             "Where everything is. Rebuilt from the code at every session start by `tools/claude/code_map.py`",
             "(not committed, so it always matches this checkout). Use it to pick the file, then `grep -n '<method>' <file>`",
             "and read around that line. Robot facts and device names: [ROBOT.md](ROBOT.md).", ""]

    files = [f for f in tracked(SRC) if f.endswith(".java")]
    by_folder = {}
    for f in files:
        by_folder.setdefault(folder_of(f), []).append(f)
    order = ["hardware", "subsystems", "opmodes/competitionTeleOp", "opmodes/competitionAutoOp",
             "opmodes/testing", "PedroPathing", ""]
    for folder in order + sorted(k for k in by_folder if k not in order):
        if folder not in by_folder:
            continue
        title = folder or "(top level)"
        lines.append("## %s/ — %s" % (title, FOLDER_PURPOSE.get(folder, "")) if folder else
                     "## (top level) — %s" % FOLDER_PURPOSE[""])
        lines.append("")
        for f in by_folder[folder]:
            code = open(os.path.join(ROOT, f), encoding="utf-8", errors="replace").read()
            n = code.count("\n") + 1
            cls, ext, doc = class_info(code)
            om = opmode_info(code)
            bits = ["%d lines" % n]
            if ext:
                bits.append("extends %s" % ext)
            if om:
                bits.append(om)
            entry = "- `%s` (%s)" % (f[len(SRC):], ", ".join(bits))
            if doc:
                entry += ": " + doc
            lines.append(entry)
            if n > METHODS_ABOVE:
                seen, documented, plain, priv = set(), [], [], []
                for name, d in methods(code):
                    bare = name.replace("private ", "")
                    if bare in seen or bare == cls:      # overloads and constructors once
                        continue
                    seen.add(bare)
                    if name.startswith("private "):
                        priv.append(bare)
                    elif d:
                        documented.append((bare, d))
                    else:
                        plain.append(bare)
                for name, d in documented:
                    lines.append("  - `%s()`: %s" % (name, d))
                if plain:
                    lines.append("  - also: " + ", ".join("`%s()`" % p for p in plain))
                if priv:
                    lines.append("  - private: " + ", ".join("`%s()`" % p for p in priv))
        lines.append("")

    tests = [f for f in tracked(TEST) if f.endswith(".java")]
    if tests:
        lines += ["## Unit tests (`TeamCode/src/test/`, no robot needed)", ""]
        for f in tests:
            code = open(os.path.join(ROOT, f), encoding="utf-8", errors="replace").read()
            lines.append("- `%s` (%s)" % (f[len(TEST):], (lambda k: "%d test%s" % (k, "" if k == 1 else "s"))(len(re.findall(r"@Test\b", code)))))
        lines.append("")

    lines += ["## Tools", ""]
    for f in tracked("tools"):
        if not f.endswith((".py", ".sh")):
            continue
        text = open(os.path.join(ROOT, f), encoding="utf-8", errors="replace").read()
        m = re.search(r'"""\s*(.+?)(?:\n\s*\n|""")', text, re.S) or re.search(r"^#\s+(?!!)(.+)$", text, re.M)
        desc = first_sentence(m.group(1)) if m else ""
        lines.append("- `%s`%s" % (f, ": " + desc if desc else ""))
    lines.append("")
    return "\n".join(lines)


def main():
    text = build()
    if "--write" in sys.argv:
        open(OUT, "w", encoding="utf-8").write(text)
        print("wrote docs/claude/CODE_MAP.md (%d lines)" % text.count("\n"))
        return 0
    if "--check" in sys.argv:
        current = open(OUT, encoding="utf-8").read() if os.path.exists(OUT) else ""
        if current != text:
            print("docs/claude/CODE_MAP.md is out of date: run python3 -I tools/claude/code_map.py --write")
            return 1
        return 0
    print(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
