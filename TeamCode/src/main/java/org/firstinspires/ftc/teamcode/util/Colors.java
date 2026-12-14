package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.robotcore.hardware.NormalizedRGBA;

import org.firstinspires.ftc.teamcode.RobotConstants;

/** Small color helpers. Hue is 0-360, saturation and value are 0-1. */
public final class Colors {
    private Colors() {}

    public static void rgbToHsv(float r, float g, float b, float[] hsv) {
        float max = Math.max(r, Math.max(g, b));
        float min = Math.min(r, Math.min(g, b));
        float delta = max - min;
        float hue;
        if (delta == 0f) {
            hue = 0f;
        } else if (max == r) {
            hue = 60f * (((g - b) / delta) % 6f);
        } else if (max == g) {
            hue = 60f * (((b - r) / delta) + 2f);
        } else {
            hue = 60f * (((r - g) / delta) + 4f);
        }
        if (hue < 0f) {
            hue += 360f;
        }
        hsv[0] = hue;
        hsv[1] = max == 0f ? 0f : delta / max;
        hsv[2] = max;
    }

    public static boolean present(NormalizedRGBA color) {
        float brightest = Math.max(color.red, Math.max(color.green, color.blue));
        return color.alpha >= RobotConstants.BALL_PRESENT_ALPHA
                || brightest >= RobotConstants.BALL_PRESENT_VALUE;
    }

    public static BallKind classify(NormalizedRGBA color, Alliance alliance) {
        if (!present(color)) {
            return BallKind.NONE;
        }
        float[] hsv = new float[3];
        rgbToHsv(color.red, color.green, color.blue, hsv);
        boolean saturated = hsv[1] >= RobotConstants.MIN_COLOR_SATURATION;
        boolean red = saturated && (hsv[0] <= RobotConstants.RED_HUE_MAX || hsv[0] >= RobotConstants.RED_HUE_WRAP);
        boolean blue = saturated && hsv[0] >= RobotConstants.BLUE_HUE_MIN && hsv[0] <= RobotConstants.BLUE_HUE_MAX;
        if (alliance == null) {
            // No alliance picked yet: do not call a colored ball "opponent" or "ours".
            return (red || blue) ? BallKind.UNSORTED : BallKind.POLLEN_OR_OTHER;
        }
        boolean opponent = alliance == Alliance.RED ? blue : red;
        boolean ours = alliance == Alliance.RED ? red : blue;
        if (opponent) {
            return BallKind.OPPONENT_NECTAR;
        }
        if (ours) {
            return BallKind.ALLIANCE_NECTAR;
        }
        return BallKind.POLLEN_OR_OTHER;
    }
}
