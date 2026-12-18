"""R-021: each actuator is commanded by exactly one subsystem. A shared output (an LED both the
shooter and turret set) becomes a system service that picks a winner (ARCHITECTURE.md).
Why: two writers to one motor/servo fight every loop and nobody owns its safety limits.

Detects writes like robot.<field>.setPower(...) or <alias>.setPosition(...) where <alias> = robot.<field>.
STATE verifying: proven on fixtures; the lead runs it on the real code (gate step 5) before it fails builds."""
import re

ID, SLUG, STATE, SCOPE = "R-021", "shared-actuator", "verifying", "class"
TITLE = "Each actuator has one owning subsystem"
HW = r"(?:this\.)?(?:robot|hw|hardware)"
WRITE = r"\.\s*(?:setPower|setPosition|setVelocity|setTargetPosition|setPwmRange|setPwmEnable)\s*\("


def writes(code):
    alias = {a: f for a, f in re.findall(r"\b(\w+)\s*=\s*%s\.(\w+)\s*;" % HW, code)}
    fields = set(re.findall(r"\b%s\.(\w+)\s*%s" % (HW, WRITE), code))
    for a in re.findall(r"\b(?:this\.)?(\w+)\s*%s" % WRITE, code):
        if a in alias:
            fields.add(alias[a])
    return fields


def owners(ctx):
    if not hasattr(ctx, "_r021"):
        m = {}
        for n, c in ctx.classes.items():
            if c["under"].startswith("subsystems/") and n.lower().endswith("subsystem"):
                for f in writes(c["code"]):
                    m.setdefault(f, set()).add(n)
        ctx._r021 = m
    return ctx._r021


def check(name, c, ctx):
    out = []
    for field, who in sorted(owners(ctx).items()):
        if name in who and len(who) > 1:
            others = ", ".join(sorted(who - {name}))
            out.append("%s commands robot.%s, which %s also commands; give it one owner or a system "
                       "service that arbitrates (ARCHITECTURE.md) [R-021]" % (name, field, others))
    return out
