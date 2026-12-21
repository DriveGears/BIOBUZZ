package org.firstinspires.ftc.teamcode.subsystems.turret;

import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.BLUE_AUDIENCE_CLUSTER_FIRST_ID;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.BLUE_SCORING_CLUSTER_FIRST_ID;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.CLUSTER_SWITCH_CONFIRM_FRAMES;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.RED_AUDIENCE_CLUSTER_FIRST_ID;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.RED_SCORING_CLUSTER_FIRST_ID;

import com.qualcomm.hardware.limelightvision.LLResultTypes;

import org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.Alliance;

import java.util.ArrayList;
import java.util.List;

/**
 * Picks the upward CELL of our alliance as the shooting target. Switching to the
 * other CELL needs CLUSTER_SWITCH_CONFIRM_FRAMES frames in a row, so one wrong
 * tag frame cannot flip the target.
 */
public final class ClusterSelector {

    /** Called the moment a CELL switch is confirmed, before the new target's tags are returned. */
    public interface SwitchListener {
        void onCellSwitch(int previousFirstId, int newFirstId);
    }

    private final SwitchListener listener;
    private Alliance alliance = Alliance.BLUE;
    private int selectedFirstId = -1;
    private double selectedRollDeg = Double.NaN;
    private int selectedTagId = -1;
    private int pendingFirstId = -1;
    private int pendingFrames;
    private double pendingLastFrameTimestamp = Double.NaN;

    public ClusterSelector(SwitchListener listener) {
        this.listener = listener;
    }

    /** Returns true if the alliance changed (the selection is then cleared). */
    public boolean setAlliance(Alliance next) {
        if (next == null || alliance == next) return false;
        alliance = next;
        selectedFirstId = -1;
        selectedRollDeg = Double.NaN;
        selectedTagId = -1;
        clearPending();
        return true;
    }

    /** Tags of the selected target CELL in this frame, or an empty list. */
    public List<LLResultTypes.FiducialResult> select(
            List<ClusterCandidate> candidates, double frameTimestamp) {
        List<LLResultTypes.FiducialResult> empty = new ArrayList<>();
        if (candidates == null || candidates.isEmpty()) {
            selectedRollDeg = Double.NaN;
            clearPending();
            return empty;
        }

        int firstClusterId = alliance == Alliance.RED
                ? RED_SCORING_CLUSTER_FIRST_ID : BLUE_AUDIENCE_CLUSTER_FIRST_ID;
        int secondClusterId = alliance == Alliance.RED
                ? RED_AUDIENCE_CLUSTER_FIRST_ID : BLUE_SCORING_CLUSTER_FIRST_ID;
        ClusterCandidate first = null;
        ClusterCandidate second = null;
        for (ClusterCandidate candidate : candidates) {
            if (candidate.firstId == firstClusterId) first = candidate;
            if (candidate.firstId == secondClusterId) second = candidate;
        }
        ClusterCandidate selected = ClusterCandidate.chooseScorable(first, second);
        if (selected == null) {
            selectedRollDeg = Double.NaN;
            clearPending();
            return empty;
        }

        if (selectedFirstId != selected.firstId) {
            int previousFirstId = selectedFirstId;
            if (pendingFirstId != selected.firstId) {
                pendingFirstId = selected.firstId;
                pendingFrames = 1;
                pendingLastFrameTimestamp = frameTimestamp;
            } else if (frameTimestamp != pendingLastFrameTimestamp) {
                pendingFrames++;
                pendingLastFrameTimestamp = frameTimestamp;
            }
            if (pendingFrames < CLUSTER_SWITCH_CONFIRM_FRAMES) {
                selectedRollDeg = Double.NaN;
                return empty;
            }
            selectedFirstId = selected.firstId;
            listener.onCellSwitch(previousFirstId, selected.firstId);
        }
        clearPending();
        selectedRollDeg = selected.rollDeg;
        selectedTagId = Integer.MAX_VALUE;
        for (LLResultTypes.FiducialResult tag : selected.tags) {
            selectedTagId = Math.min(selectedTagId, tag.getFiducialId());
        }
        return selected.tags;
    }

    public void clearPending() {
        pendingFirstId = -1;
        pendingFrames = 0;
        pendingLastFrameTimestamp = Double.NaN;
    }

    public Alliance getAlliance() { return alliance; }
    public int getSelectedFirstId() { return selectedFirstId; }
    public double getSelectedRollDeg() { return selectedRollDeg; }
    public int getSelectedTagId() { return selectedTagId; }
    public int getPendingFirstId() { return pendingFirstId; }
    public int getPendingFrames() { return pendingFrames; }

    /** True while a switch to the other CELL is waiting for confirmation frames. */
    public boolean isSwitchPending() { return pendingFrames > 0; }

    public String getSelectedName() {
        switch (selectedFirstId) {
            case RED_SCORING_CLUSTER_FIRST_ID: return "RED SCORING";
            case RED_AUDIENCE_CLUSTER_FIRST_ID: return "RED AUDIENCE";
            case BLUE_AUDIENCE_CLUSTER_FIRST_ID: return "BLUE AUDIENCE";
            case BLUE_SCORING_CLUSTER_FIRST_ID: return "BLUE SCORING";
            default: return "NONE";
        }
    }
}
