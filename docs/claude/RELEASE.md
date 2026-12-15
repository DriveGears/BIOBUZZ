# Competition release checklist

A "release" is the exact code the robot runs at an event. It's a tag on master,
`comp-<yyyy-mm-dd>-<event>`, and GitHub builds a downloadable app for it automatically.
**Only the lead creates release tags.** Claude may prepare everything and run the commands
when the lead asks for the release in this session.

## 1–3 days before the event
1. Freeze: only bug fixes merge to master from now on (tell the team; PRs say "freeze fix").
2. Every competition OpMode used at the event was robot-tested on the current master:
   check `logs/deploy_history.jsonl` / tuning reports for a run on the master commit.
3. Open issues labelled `bug`: none that affect match OpModes (or the lead accepts them).
4. Automatic checks on master are green (`gh run list --branch master --limit 1`).

## Make the release (lead)
```bash
git fetch origin && git switch master && git pull
git tag -a comp-<yyyy-mm-dd>-<event> -m "<event>: <one line on what's in it>"
git push origin comp-<yyyy-mm-dd>-<event>
```
GitHub Actions builds it and attaches `TeamCode-<tag>.apk` to a Release (~3 minutes):
`gh release view comp-<...>`.

## Install it on the robot
```bash
python3 tools/deploy/auto_deploy.py install-release comp-<yyyy-mm-dd>-<event>
python3 tools/deploy/auto_deploy.py status      # confirms what's installed
```
On the Driver Station, INIT any OpMode: the `Log` line ends with `code master@<commit>`; it must
match the tag's commit (`git rev-list -n 1 comp-<...>`).
Download the APK onto the laptop **before** the event (`install-release` keeps a copy in
`logs/releases/`), so installing at the venue needs no internet.

## At the event
- Install only the release (or a new hot-fix release). Avoid branch deploys during an event.
- Hot fix: fix on a branch → PR → lead approves → new tag `comp-<date>-<event>-fix1` → install-release.
  No internet: build the fix locally, `deploy --offline`, and do the PR/tag as soon as you're online.
- Keep every match's logs (`auto_deploy.py logs` between matches when there's time).

## After the event
Note results and problems in a tuning report; open issues for each problem (with logs); lift the freeze.

An old release can be rebuilt any time: GitHub → Actions → build → Run workflow → ref = the tag.
