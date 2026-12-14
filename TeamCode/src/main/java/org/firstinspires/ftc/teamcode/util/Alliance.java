package org.firstinspires.ftc.teamcode.util;

/**
 * Alliance color for nectar sorting. TeleOp init sets this with the D-pad.
 * Each auto sets it too, so a TeleOp started after auto keeps that alliance
 * until the driver picks again. Cleared when the robot controller app restarts.
 */
public enum Alliance {
    RED,
    BLUE;

    public static Alliance selected;

    public Alliance opponent() {
        return this == RED ? BLUE : RED;
    }
}
