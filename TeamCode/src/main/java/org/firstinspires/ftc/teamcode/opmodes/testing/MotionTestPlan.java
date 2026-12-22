package org.firstinspires.ftc.teamcode.opmodes.testing;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * Scripted drive pattern for the turret tracking motion test (pure logic, no hardware).
 *
 * Each move step drives out to +amplitude, across to -amplitude and back to 0, measured from
 * where the step started (strafe: inches along the robot's starting sideways axis; drive: inches
 * along its starting forward axis; turn: degrees of heading change). It does not assume which motor sign moves which way: the side reached
 * first defines "+". Safety: a step stops the whole test if it goes SAFETY_MARGIN past its
 * amplitude, or if one leg takes longer than LEG_TIMEOUT_S (robot blocked or odometry dead).
 */
public final class MotionTestPlan {
    public static final double SAFETY_MARGIN_IN = 8.0;
    public static final double SAFETY_MARGIN_DEG = 30.0;
    public static final double LEG_TIMEOUT_S = 4.0;

    public enum Kind { HOLD, STRAFE, TURN, DRIVE }

    public static final class Step {
        public final Kind kind;
        public final double power;
        public final double amplitude;
        public final int cycles;
        public final double holdSeconds;
        public final String name;

        private Step(Kind kind, double power, double amplitude, int cycles, double holdSeconds, String name) {
            this.kind = kind;
            this.power = power;
            this.amplitude = amplitude;
            this.cycles = cycles;
            this.holdSeconds = holdSeconds;
            this.name = name;
        }

        public static Step hold(double seconds) {
            return new Step(Kind.HOLD, 0, 0, 0, seconds, "hold");
        }

        public static Step strafe(double power, double amplitudeIn, int cycles) {
            return new Step(Kind.STRAFE, power, amplitudeIn, cycles, 0,
                    String.format(java.util.Locale.US, "strafe_p%.2f", power));
        }

        public static Step drive(double power, double amplitudeIn, int cycles) {
            return new Step(Kind.DRIVE, power, amplitudeIn, cycles, 0,
                    String.format(java.util.Locale.US, "drive_p%.2f", power));
        }

        public static Step turn(double power, double amplitudeDeg, int cycles) {
            return new Step(Kind.TURN, power, amplitudeDeg, cycles, 0,
                    String.format(java.util.Locale.US, "turn_p%.2f", power));
        }
    }

    /** What to send to the drive this loop. forward/strafe/turn are mecanum inputs in -1..1. */
    public static final class Command {
        public final double forward;
        public final double strafe;
        public final double turn;
        public final int stepIndex;
        public final int leg;
        public final boolean done;
        public final String abortReason;

        Command(double strafe, double turn, int stepIndex, int leg, boolean done, String abortReason) {
            this(0, strafe, turn, stepIndex, leg, done, abortReason);
        }

        Command(double forward, double strafe, double turn, int stepIndex, int leg, boolean done,
                String abortReason) {
            this.forward = forward;
            this.strafe = strafe;
            this.turn = turn;
            this.stepIndex = stepIndex;
            this.leg = leg;
            this.done = done;
            this.abortReason = abortReason;
        }
    }

    /** The standard pattern: slow then about half match speed, strafing and turning. */
    public static List<Step> standardPlan() {
        List<Step> s = new ArrayList<>();
        s.add(Step.hold(3.0));
        // 0.30 strafe did not move the robot at all (20261218_193939_trackmotion: wheels drew
        // current, odometry 0.0 in over 4 s): mecanum strafing needs more power than driving.
        s.add(Step.strafe(0.45, 18, 2));
        s.add(Step.hold(1.5));
        s.add(Step.turn(0.30, 60, 2));
        s.add(Step.hold(1.5));
        s.add(Step.strafe(0.65, 18, 2));
        s.add(Step.hold(1.5));
        s.add(Step.turn(0.50, 60, 2));
        s.add(Step.hold(2.0));
        return Collections.unmodifiableList(s);
    }

    /**
     * Flower2 check: the turret holds a far angle (about +300 ticks, hive behind the robot) where
     * the 2 Tips auto oscillated (20261222_131504_auto). Long still holds to measure settling,
     * plus small strafes only: turns would push the target past the +330 soft limit.
     */
    public static List<Step> flower2Plan() {
        List<Step> s = new ArrayList<>();
        s.add(Step.hold(6.0));
        s.add(Step.strafe(0.45, 12, 2));
        s.add(Step.hold(4.0));
        s.add(Step.strafe(0.65, 12, 2));
        s.add(Step.hold(4.0));
        return Collections.unmodifiableList(s);
    }

    /** Flower2 check, forward/back: the turret holds its far angle while the robot drives 12 in. */
    public static List<Step> flower2ForwardBackPlan() {
        List<Step> s = new ArrayList<>();
        s.add(Step.hold(5.0));
        s.add(Step.drive(0.35, 12, 2));
        s.add(Step.hold(4.0));
        s.add(Step.drive(0.55, 12, 2));
        s.add(Step.hold(4.0));
        return Collections.unmodifiableList(s);
    }

    /**
     * Flower2 check, wrap-around: from a turret aim near +300 ticks, a 40 deg robot turn moves the
     * aim ~85 ticks, past the +330 soft limit, so the turret must wrap to the negative side; the
     * other direction brings it back into range. Slow, then faster. Holds measure settling.
     */
    public static List<Step> flower2WrapPlan() {
        List<Step> s = new ArrayList<>();
        s.add(Step.hold(4.0));
        s.add(Step.turn(0.25, 40, 2));
        s.add(Step.hold(4.0));
        s.add(Step.turn(0.40, 40, 2));
        s.add(Step.hold(4.0));
        return Collections.unmodifiableList(s);
    }

    private final List<Step> steps;
    private int stepIndex = -1;
    private double stepStartS;
    private double legStartS;
    /** Leg 0 = out to +A, then alternating across (-A, +A, ...), last leg back to 0. */
    private int leg;
    private double firstSideSign;
    private double direction;
    private String abortReason;
    private boolean done;

    public MotionTestPlan(List<Step> steps) {
        this.steps = steps;
    }

    public List<Step> getSteps() { return steps; }

    /**
     * @param nowS          time in seconds
     * @param displacement  for STRAFE: inches from the step start along the starting sideways
     *                      axis; for DRIVE: inches along the starting forward axis; for TURN:
     *                      degrees of heading change since the step start.
     *                      Caller supplies the one matching the current step (see currentKind()).
     * @param poseValid     odometry is working; the test stops if not
     */
    public Command update(double nowS, double displacement, boolean poseValid) {
        if (done) return finished();
        if (stepIndex < 0) startStep(0, nowS);
        Step step = steps.get(stepIndex);

        if (step.kind == Kind.HOLD) {
            if (nowS - stepStartS >= step.holdSeconds) {
                if (!advance(nowS)) return finished();
                return update(nowS, 0, poseValid);
            }
            return new Command(0, 0, stepIndex, 0, false, null);
        }

        if (!poseValid) return abort("odometry not valid during " + step.name);
        double margin = step.kind == Kind.TURN ? SAFETY_MARGIN_DEG : SAFETY_MARGIN_IN;
        if (Math.abs(displacement) > step.amplitude + margin) {
            return abort(String.format(java.util.Locale.US,
                    "%s went %.1f past its %.0f limit", step.name, Math.abs(displacement), step.amplitude));
        }
        if (nowS - legStartS > LEG_TIMEOUT_S) {
            return abort(step.name + " leg " + leg + " took longer than " + LEG_TIMEOUT_S + " s");
        }

        int lastLeg = 2 * step.cycles;
        if (leg == 0) {
            if (Math.abs(displacement) >= step.amplitude) {
                firstSideSign = Math.signum(displacement);
                nextLeg(nowS);
            }
        } else if (leg < lastLeg) {
            // Odd legs head to the far side (-A), even legs back to the first side (+A).
            double wantSign = (leg % 2 == 1) ? -1 : 1;
            if (displacement * firstSideSign * wantSign >= step.amplitude) nextLeg(nowS);
        } else {
            // Last leg: back past the starting point.
            if (displacement * firstSideSign * -direction <= 0) {
                if (!advance(nowS)) return finished();
                return update(nowS, 0, poseValid);
            }
        }
        double cmd = direction * step.power;
        switch (step.kind) {
            case STRAFE: return new Command(0, cmd, 0, stepIndex, leg, false, null);
            case DRIVE:  return new Command(cmd, 0, 0, stepIndex, leg, false, null);
            default:     return new Command(0, 0, cmd, stepIndex, leg, false, null);
        }
    }

    public Kind currentKind() {
        return stepIndex < 0 || done ? Kind.HOLD : steps.get(stepIndex).kind;
    }

    /** True when the caller should re-take its displacement origin (a new step started). */
    public boolean isNewStep(int lastSeenStepIndex) { return stepIndex != lastSeenStepIndex; }

    public boolean isDone() { return done; }
    public String getAbortReason() { return abortReason; }
    public int getStepIndex() { return stepIndex; }
    public int getLeg() { return leg; }

    private void startStep(int index, double nowS) {
        stepIndex = index;
        stepStartS = nowS;
        legStartS = nowS;
        leg = 0;
        firstSideSign = 0;
        direction = 1;
    }

    private void nextLeg(double nowS) {
        leg++;
        legStartS = nowS;
        direction = -direction;
    }

    private boolean advance(double nowS) {
        if (stepIndex + 1 >= steps.size()) {
            done = true;
            return false;
        }
        startStep(stepIndex + 1, nowS);
        return true;
    }

    private Command abort(String reason) {
        abortReason = reason;
        done = true;
        return finished();
    }

    private Command finished() {
        return new Command(0, 0, stepIndex, leg, true, abortReason);
    }
}
