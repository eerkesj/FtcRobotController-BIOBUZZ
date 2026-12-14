package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Hardware;
import org.firstinspires.ftc.teamcode.RobotConstants;

/**
 * Two goBILDA RGB pucks on servo ports.
 *
 * <p>The positions in {@link RobotConstants} are placeholders, not the goBILDA
 * color chart. The pattern is still real: the turret puck changes with shot
 * state, and the rear puck changes with the ball count. Paste the chart into
 * those constants and the colors will match the names.
 */
public class Leds {
    public enum TurretLight { OFF, READY, WORKING, BLOCKED, REJECT }

    private final Servo turret;
    private final Servo rear;
    private final ElapsedTime clock = new ElapsedTime();

    private TurretLight turretLight = TurretLight.OFF;
    private int ballCount;

    public Leds(HardwareMap hardwareMap) {
        turret = Hardware.get(hardwareMap, Servo.class, RobotConstants.LED_TURRET);
        rear = Hardware.get(hardwareMap, Servo.class, RobotConstants.LED_REAR);
        clock.reset();
    }

    public void setTurretLight(TurretLight light) {
        turretLight = light;
    }

    public void setBallCount(int count) {
        ballCount = count;
    }

    public void update() {
        turret.setPosition(turretPosition());
        rear.setPosition(countPosition(ballCount));
    }

    public void stop() {
        turret.setPosition(RobotConstants.LED_OFF);
        rear.setPosition(RobotConstants.LED_OFF);
    }

    private double turretPosition() {
        if (turretLight == TurretLight.REJECT) {
            boolean on = ((int) (clock.seconds() * 4.0)) % 2 == 0;
            return on ? RobotConstants.LED_RED : RobotConstants.LED_OFF;
        }
        if (turretLight == TurretLight.READY) {
            return RobotConstants.LED_GREEN;
        }
        if (turretLight == TurretLight.WORKING) {
            return RobotConstants.LED_YELLOW;
        }
        if (turretLight == TurretLight.BLOCKED) {
            return RobotConstants.LED_RED;
        }
        return RobotConstants.LED_OFF;
    }

    /** Design intent: 0 off, 1 white, 2 blue, 3 purple, 4 green. Positions are still TODO. */
    private static double countPosition(int count) {
        if (count <= 0) {
            return RobotConstants.LED_OFF;
        }
        if (count == 1) {
            return RobotConstants.LED_WHITE;
        }
        if (count == 2) {
            return RobotConstants.LED_BLUE;
        }
        if (count == 3) {
            return RobotConstants.LED_PURPLE;
        }
        return RobotConstants.LED_GREEN;
    }
}
