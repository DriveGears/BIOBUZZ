# Handoff: nikitaartsim/turret-tune
Updated: 2026-12-18 21:05 by Nikita (with Claude). Based on emil/vision-odom (draft PR #8), so it
includes Emil's vision localization (fusion OFF by default).

## Workshop update: 2026-12-19 (findings only; no behavior changes)

- **NEW PRIORITY from `20261219_171014_teleop`: pause shooting/lead tuning and inspect shooter loading/power.** Targets stay 2975-2987.236 RPM, but output is full for about 105.6 s; about 82.2 s have command >2900, actual <2000 and power >=0.99, all with forward transfer OFF. Intake remains ON in representative samples. Around 100 s: command 2975, actual ~1029, power 1, current ~6.77 A, turret -67. Around 112 s after returning toward forward: actual ~2914, power ~0.65, current ~1.79 A, turret -12. Other severe intervals also occur at negative turret angles. Strong association with load/interference/ball pressure; not proof of physical cause. Some voltage dips into 9.x V also require battery/connection checks. Do not increase gains/RPM or leave it laboring at full output.
- Power OFF, clear balls safely and inspect flywheel/hood/belt/bearings, turret-to-base interference and wiring with build lead. After inspection, briefly use Shooter RPM Tester at fixed 2975, empty robot, intake/feed OFF, no driving/turret motion; STOP immediately if it labors. Compare suspect angles only if mechanically safe, repositioning with power OFF. First feed begins ~17.42 s at ~2829 RPM, readiness false, lasts ~1.03 s: cadence/indexing needs later work. User's motion-direction misses suggest a future 600 -> 650 ms lead trial, but defer until RPM holds and clean single shots return. Full evidence and superseding next steps are at the top of the personal runbook; no behavior changes or uploads made.
- Latest `20261219_163750_teleop` review: 7,956 rows / 126.6 s, pose corrections/shooter/feed OFF, limits -80/690, no clamp/hard-limit flags. Median vision/odometry disagreement is 1.69 in for inferred both-near-up frames; near the red/blue state transitions at 92.49/95.09 s, per-tag spread briefly reaches a group median 30.62 in; inferred both-far-up frames have 6.47 in disagreement and 2.24 in spread. Positions/tags also changed: not measured true error or a controlled tip comparison. Verify whether both physical HIVEs actually changed. Repeat a stationary, fixed-turret before/after tip of ONE HIVE and record both actual states/tip times. Keep fusion OFF and do not tune trust to hide bias.
- One `FAULT_BAD_READ` at about 126.67 s near STOP: investigate if repeated before faster motion. Latest run contains no shots and cannot tune flywheel recovery or flight time. Full 3D remains unverified by camera screenshots/export; Java config does not record that setting.
- **TODO: re-enable/verify Full 3D on the replacement Limelight, Pipeline 1 -> Advanced.** Save/export camera settings and verify persistence after a normal power cycle. Emil recorded marker size 82.55 mm, downscale 1.5, Full 3D Yes, camera robot-pose fields zero. Confirm actual tag size/setup; a Git commit does not configure the camera.
- User reports shooter range pairs actual/reported about 55/33, 60/40 and 84/60 inches, low shots, and displaced red/pink position trails in the Python viewer. Horizontal versus slanted tape measurement and tag versus opening endpoints are not yet established. Do not add a fixed offset or assume enabling 3D fixes angle-based range/localization.
- Keep applied vision pose fusion OFF. Viewer dots are successive current vision position estimates, not future-position predictions. Verify configured starting pose (56,8,0), camera geometry, HIVE states/map and turret zero; isolate stationary turret sweep, straight displacement and small chassis turns before changing lookahead/filter trust.
- Current local source minimum/maximum is -80/690; supplied logs used -30/690. Verify installed settings and physical safety; do not widen travel automatically. Earlier installed-revision/default-flight statements in this historical handoff are not current robot verification.
- User reports one-ball strafing shots consistent. Remaining target is repeatable other motions and multi-ball bursts, retaining qualifier flywheel PID/table as a baseline. New `20261219_154014_testteleop` log has shooter OFF throughout, so it is not shot/recovery evidence.
- Protection review: retain limits, power/stall guards, two-tick tolerance and outlier checks. ShotGate is broad bump protection, not RPM/validity/clamp/fault gating. Range freeze lasts throughout continuous feeding and 300 ms afterward to reject shot-corrupted vision; review moving-range handling and RPM-based feed pacing from paired burst logs rather than removing safeguards.
- **Next test after inspection:** Shooter RPM Tester at fixed 2975 RPM, empty robot, intake OFF (do not press RT), feed OFF (do not press A), no driving; LT toggles flywheel. Test briefly near forward and STOP immediately if it labors. Compare a suspect turret angle only if the build lead judges it safe, repositioning with power OFF. Save matching loop CSV/config/events and record actual turret angle and any rubbing/load observations. Do not continue moving-shot/continuous-burst tests until fixed-RPM holding is healthy. Keep flight time 600 ms during diagnosis; a later 650 ms comparison is a candidate, not a validated fix.
- This team handoff supersedes the historical next-step suggestion below. The detailed personal workshop runbook stays local and is not required to follow these findings. No behavior edits, uploads or verified hardware fixes were performed for this update; raw logs remain local and are identified by filename for follow-up.

## Goal
Shoot-on-the-move (SOTM): accurate turret tracking while driving, then aim for ball flight.
Lead's rule for this branch: **don't upload until Nikita says so.** Robot runs `2e0a098`.

## Done (with evidence)
| Commit | Change | Evidence |
|---|---|---|
| 9055480 | No breakaway push inside the 2-tick tolerance | still: 11.5 -> 0 power flips/s, err 1.0 -> 0.3-0.5 deg (141230 vs 1732xx) |
| d554bc7 | Shooter fast-recovery boost also finishes the spin-up | not yet measured |
| 8ef9bc5 | Shooter at-speed tolerance 32/50 -> 50/65 RPM (encoder steps are ~43 RPM) | replay of 37 spin-ups; not yet measured live |
| d57d5a1 | REVERT of 1-tick tolerance (oscillated 7 ticks, 16 flips/s, 180518) | back to steady |
| 3bbecdf | Soft limits -115/600 -> -270/690 (hand-measured ends -296/+716) | protected values updated |
| b11b063 | TICKS_PER_DEGREE 1.77 -> 2.10 (full turn by hand = 752/757 ticks, 184851) | |
| 59941f8, bd3d5be | **Turret Tracking Motion Test** OpMode (drives a fixed pattern itself) | runs complete |
| d4cd73e | Prediction lead split: driving 80 ms, turning 20 ms | moving err p50 ~1.3, p90 ~3.0 deg (195703) |
| 2e0a098 | `SHOT_FLIGHT_TIME_MS` flight lead for SOTM, **default 0 = off**, Dashboard-tunable | not yet tuned |

Motion test results (same pattern, |err| p50 / p90 deg):

| Run | strafe slow | strafe med | turn slow | turn med |
|---|---|---|---|---|
| 194436 (80 ms all) | 0.54 / 1.79 | 1.04 / 2.62 | 2.42 / 4.14 | 1.51 / 4.15 |
| 195119 (20 ms all) | 2.28 / 3.71 | 2.43 / 4.17 | 1.30 / 2.73 | 1.50 / 3.22 |
| 195703 (split) | 1.09 / 2.25 | 1.52 / 3.67 | 1.19 / 2.74 | 1.37 / 3.46 |

## Known problems
1. **Shakes/overshoots when turned far around (300+ ticks)**; clean near forward. At 378 ticks it sat
   8 ticks short with 0.29 power. Likely cable/belt drag: check by hand (robot off). Lead hasn't checked yet.
2. **Still error ~0.8 deg** = the 2-tick tolerance (0.95 deg). 1 tick oscillated (vision noise while
   moving). Idea: once stopped >250 ms, one small correction toward the averaged still-frame target.
   The stall guard can also hold it 3 ticks off (195119 start).
3. **Aim offset** ("too far left") was measured before the 2.10 gearing fix: re-trim
   AIM_OFFSET_DEG in the turret test.
4. Shooter changes d554bc7/8ef9bc5 are unmeasured (watch overshoot after spin-up).

## Next step (exact)
1. Tune `SHOT_FLIGHT_TIME_MS` live (FTC Dashboard -> turretSubsystem): TeleOp, strafe slowly past the
   hive shooting both ways. Start 300; balls land toward the driving direction -> +50, the other
   side -> -50. Put the final value in code.
2. Then: RPM for the distance change while moving (step 5), drag check (problem 1), still error (problem 2).
