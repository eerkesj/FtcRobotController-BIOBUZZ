package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;

/** Looks up a configured device and names it in the error if the Driver Hub config is missing it. */
public final class Hardware {
    private Hardware() {}

    public static <T> T get(HardwareMap map, Class<T> type, String name) {
        try {
            return map.get(type, name);
        } catch (Exception e) {
            throw new IllegalStateException(
                    "Config is missing \"" + name + "\" (" + type.getSimpleName()
                            + "). Names and hub ports are listed at the top of RobotConstants.",
                    e);
        }
    }

    /** Returns null when {@code enabled} is false, so optional hardware stays off the config. */
    public static <T> T getIfEnabled(HardwareMap map, Class<T> type, String name, boolean enabled) {
        if (!enabled) {
            return null;
        }
        return get(map, type, name);
    }
}
