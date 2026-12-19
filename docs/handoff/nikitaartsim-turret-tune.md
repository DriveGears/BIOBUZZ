# Handoff: nikitaartsim/turret-tune
Updated: 2026-12-18 21:05 by Nikita (with Claude). Based on emil/vision-odom (draft PR #8), so it
includes Emil's vision localization (fusion OFF by default).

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
