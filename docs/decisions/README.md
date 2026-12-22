# Decision records

Short notes on **why** an important choice was made, so nobody re-argues it or undoes it
by accident months later. Code and commits show *what* changed; these show *why*.

Write one when a choice is hard to reverse or easy to undo by mistake: the team process, the
choice of a library or sensor, a control approach, a competition strategy that shapes code,
or a tuning choice that looks wrong but isn't (e.g. "turret kP is low on purpose because …").

- File: `NNNN-short-title.md`, numbered in order. Copy [TEMPLATE.md](TEMPLATE.md).
- Never edit an accepted decision's reasoning. To change it, write a new record that
  replaces it, and set the old one's status to `Replaced by NNNN`.
- New records go through a normal pull request (the lead approves).

| # | Decision | Status |
|---|---|---|
| [0001](0001-protected-master-and-student-branches.md) | Protected master, one branch per student, lead approval | Accepted |
| [0002](0002-telemetry-in-every-opmode.md) | Every OpMode records with FlightRecorder | Accepted |
| [0003](0003-software-factory.md) | Turn these safeguards into the FTC Software Factory | Proposed |
| [0005](0005-three-leads.md) | Three leads (Nikita, Kayla, Edward) can approve, incl. protected changes | Accepted |
