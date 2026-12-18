# Proof records

One JSON file per robot test, written by `python3 -I tools/verify/proof.py ... --write`
(docs/claude/VERIFICATION.md). Commit each with the change it proves. Never edit one; a retest
writes a new file.
