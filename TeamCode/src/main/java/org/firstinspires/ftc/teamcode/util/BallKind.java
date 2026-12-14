package org.firstinspires.ftc.teamcode.util;

/**
 * What a color sensor thinks it is looking at.
 * POLLEN_OR_OTHER is anything present that is not a saturated red or blue.
 * Pollen's real hue still has to be calibrated; this name is honest about that.
 */
public enum BallKind {
    NONE,
    POLLEN_OR_OTHER,
    ALLIANCE_NECTAR,
    OPPONENT_NECTAR,
    /** A saturated red or blue ball seen before the driver has picked an alliance. */
    UNSORTED
}
