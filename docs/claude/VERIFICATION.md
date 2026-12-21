# Verification: code checks and proofs

A change "works" only when it has **both** kinds of verification. Say which kind you have; never
call a change working with only the first (R-103).

| | Code verification | Proof |
|---|---|---|
| Question | Does the code do what we wrote? | Does the robot do what we wanted? |
| Evidence | Lint (RULES.md), build, unit tests | A robot log from a clean commit on this branch, checked against acceptance criteria |
| When | Every commit and push (commit gate, pre-commit hook, GitHub) | After each robot test |
| Tool | `check_conventions.py`, `test_rules.py`, `./gradlew :TeamCode:testDebugUnitTest` | `python3 -I tools/verify/proof.py` |
| Saved as | GitHub check result | `proofs/<date>_<test-id>.json`, committed with the change |

## Code verification

- **Lint**: `python3 -I tools/ci/check_conventions.py` (rules by ID in [RULES.md](RULES.md)).
  When a lint rule itself changes: `python3 -I tools/lint/test_rules.py`.
- **Unit tests** for pure logic: tables, controllers, angle math (TESTING.md).
- **Safety properties**: for soft limits, stall guards and speed caps, add a test that feeds
  thousands of random inputs (fixed seed) and asserts the output never leaves its limits:
  `for (int i = 0; i < 10000; i++) { ... assertTrue(out >= MIN && out <= MAX); }`. This is the
  closest thing to a proof FTC Java has, and it runs on every push with no robot.

## Proof

### 1. Before the test: the criteria exist

Each subsystem has `tools/verify/acceptance/<subsystem>.json`: what "works" means, in numbers
(types and fields: `python3 -I tools/verify/proof.py` with no arguments). Criteria are written
**before** the test, so the result can't be argued afterwards (R-106). A new file starts as
`draft`; the lead sets the real limits and `approved` in a pull request. If the test needs a
criterion that doesn't exist yet, add it (as draft) in the test plan and tell the programmer.

The test plan (TESTING.md) names a `test_id` and the criterion IDs it will check, e.g.
`shooter-kp-step-3: SHOOT-A1, SHOOT-A3`.

### 2. After the test: check and save

```
python3 tools/deploy/auto_deploy.py logs
python3 -I tools/log_summary.py --list                      # pick the run: time, OpMode, code
python3 -I tools/verify/proof.py <run> --criteria shooter --only SHOOT-A1,SHOOT-A3 \
    --test-id shooter-kp-step-3 --programmer <name> --observed "<what they saw>" --write
```

It prints each criterion with its number, checks that the run's code is a clean commit on this
branch (`log_summary.py --evidence`), and gives one verdict:

| Verdict | Meaning | What to do |
|---|---|---|
| `pass` | every criterion passed, code matches | commit the proof with the change; cite it in the PR |
| `fail` | a criterion failed | adjust one thing and retest, or roll back (TESTING.md) |
| `not-evidence` | the run's code is dirty or not on this branch | commit, redeploy, rerun |
| `draft-criteria` | criteria not approved yet | fine for exploring; doesn't count as proof |

Also read the programmer's observation beside the numbers. If they disagree (it looked wrong but
passed), say so and investigate both; the criteria may be missing something.

### 3. In the pull request

List each proof file: `proofs/2026-12-16_shooter-kp-step-3.json — pass`. A behaviour change with
no passing proof is labelled "builds; needs a robot test", never "works". The tuning report
(TESTING.md) links the proof instead of repeating its numbers.

## Rules for proofs

- One proof per test; never edit a saved proof. A retest writes a new file.
- A proof is never made from a simulated or replayed run.
- Changing an approved limit is a protected change: say why, cite the log, the lead approves.
