package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.Drive;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Leds;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

/**
 * The whole robot. OpModes talk to the subsystems through this object and call
 * {@link #update()} once per loop.
 */
public class Robot {
    public final Drive drive;
    public final Shooter shooter;
    public final Turret turret;
    public final Intake intake;
    public final Leds leds;
    private final Servo nectarArm;
    private final Servo defenseLatch;

    public Robot(HardwareMap hardwareMap) {
        drive = new Drive(hardwareMap);
        shooter = new Shooter(hardwareMap);
        turret = new Turret(hardwareMap);
        intake = new Intake(hardwareMap);
        leds = new Leds(hardwareMap);
        nectarArm = Hardware.getIfEnabled(hardwareMap, Servo.class,
                RobotConstants.NECTAR_ARM, RobotConstants.ENABLE_NECTAR_PLACER);
        defenseLatch = Hardware.getIfEnabled(hardwareMap, Servo.class,
                RobotConstants.DEFENSE_LATCH, RobotConstants.ENABLE_DEFENSE_LATCH);
        if (nectarArm != null) {
            nectarArm.setPosition(RobotConstants.NECTAR_STOW);
        }
        if (defenseLatch != null) {
            defenseLatch.setPosition(RobotConstants.DEFENSE_HOLD);
        }
    }

    public void update() {
        drive.update();
        shooter.update();
        // A ball in the gate needs the lift. That wins over a driver intake command.
        if (shooter.isFeeding()) {
            intake.commandFeed();
        }
        turret.update();
        intake.update();
        leds.update();
    }

    /**
     * Moves the nectar placer. Refuses while the positions are still both 0,
     * and the opmode is responsible for the last-60-seconds rule.
     *
     * @return false when the placer is disabled or the positions are still placeholders
     */
    public boolean setNectarPlace(boolean place) {
        if (nectarArm == null) {
            return false;
        }
        if (RobotConstants.NECTAR_STOW == RobotConstants.NECTAR_PLACE) {
            return false;
        }
        nectarArm.setPosition(place ? RobotConstants.NECTAR_PLACE : RobotConstants.NECTAR_STOW);
        return true;
    }

    /** @return false when the latch is disabled or the two positions are still equal */
    public boolean setDefenseReleased(boolean released) {
        if (defenseLatch == null) {
            return false;
        }
        if (RobotConstants.DEFENSE_HOLD == RobotConstants.DEFENSE_RELEASE) {
            return false;
        }
        defenseLatch.setPosition(released ? RobotConstants.DEFENSE_RELEASE : RobotConstants.DEFENSE_HOLD);
        return true;
    }

    public void addTelemetry(Telemetry telemetry) {
        drive.addTelemetry(telemetry);
        shooter.addTelemetry(telemetry);
        turret.addTelemetry(telemetry);
        intake.addTelemetry(telemetry);
    }

    public void stop() {
        drive.stop();
        shooter.stop();
        turret.stop();
        intake.stop();
        leds.stop();
    }
}
