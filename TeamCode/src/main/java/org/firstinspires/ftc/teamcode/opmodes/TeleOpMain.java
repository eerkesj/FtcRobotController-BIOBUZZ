package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.subsystems.Leds;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.FieldWaypoints;

/**
 * Team 30392 driver opmode.
 *
 * <pre>
 * GAMEPAD 1 (driver)
 *   Left stick            field-centric drive
 *   Right stick X         rotate
 *                         rotate released  -> hold heading while you drive
 *                         both sticks out  -> hold position (anti-push)
 *   Right trigger         intake. Stops itself at 4 balls. Reverses opposing nectar.
 *   Left trigger          spit
 *   Right bumper (hold)   SHOOT. Holds position. Opens the gate only when the
 *                         flywheel RPM is in band AND the aim is on target.
 *   Left bumper (hold)    Stage A. Turret stays at the rear lock. The robot
 *                         turns toward the Limelight target. Left stick still drives.
 *   A                     aim at the hive target the Limelight sees
 *                         (there is no hive field coordinate in this code)
 *   B                     park assist, only after FieldWaypoints is measured.
 *                         Touch a stick to cancel.
 *   X                     set the current heading as field forward
 *   Y                     nectar mode. The placer stays put until the last 60 seconds,
 *                         and only if ENABLE_NECTAR_PLACER is true.
 *   D-pad up / down       flywheel RPM trim, 50 RPM a click
 *   D-pad left / right    turret trim, 1 degree a click
 *   Left stick button     start or cancel turret homing
 *   Back + Start          release the defense latch, only if that flag is true
 *
 *   During INIT, D-pad left = blue and D-pad right = red.
 *   Color reject stays off until an alliance is picked (or an auto set one).
 *
 * GAMEPAD 2 is unused. It is free for a future operator.
 *
 * RUMBLE
 *   1 blip    a nectar was rejected
 *   2 blips   4 balls are loaded
 *   long      you have been pushing for 2 seconds and the robot is barely moving
 *   3 blips   60 seconds left (flower window) and again at 15 seconds (park)
 * </pre>
 *
 * The 2-second rumble is a reminder. This robot has no contact sensor, so it
 * cannot know a real G421 pin. The 60-second and 15-second rumbles use the
 * opmode clock, which starts when you press Play, not the field timer.
 */
@TeleOp(name = "30392 TeleOp", group = "30392")
public class TeleOpMain extends OpMode {
    private Robot robot;
    private boolean parkAssist;
    private boolean nectarMode;
    private boolean defenseRequested;
    private boolean flowerRumbled;
    private boolean parkRumbled;
    private boolean pinTiming;
    private boolean pinRumbled;
    private int seenShots;
    private final ElapsedTime pinClock = new ElapsedTime();
    private String note = "";

    @Override
    public void init() {
        robot = new Robot(hardwareMap);
        robot.intake.setAlliance(Alliance.selected);
        telemetry.addLine("30392 TeleOp");
        telemetry.addLine("Init: D-pad LEFT = blue, RIGHT = red");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        if (gamepad1.dpadLeftWasPressed()) {
            Alliance.selected = Alliance.BLUE;
            robot.intake.setAlliance(Alliance.selected);
        }
        if (gamepad1.dpadRightWasPressed()) {
            Alliance.selected = Alliance.RED;
            robot.intake.setAlliance(Alliance.selected);
        }
        telemetry.addLine("D-pad LEFT = blue, RIGHT = red");
        if (Alliance.selected == null) {
            telemetry.addLine("Alliance not picked. Color reject stays off until you pick.");
        } else {
            telemetry.addData("Alliance", Alliance.selected);
        }
        telemetry.update();
    }

    @Override
    public void start() {
        pinClock.reset();
        seenShots = robot.shooter.getShotsFired();
    }

    @Override
    public void loop() {
        double forward = -gamepad1.left_stick_y;
        double strafe = gamepad1.left_stick_x;
        double turn = gamepad1.right_stick_x;
        boolean stageA = gamepad1.left_bumper;
        boolean shoot = gamepad1.right_bumper;
        boolean sticksActive = Math.hypot(forward, strafe) > RobotConstants.STICK_DEADBAND
                || Math.abs(turn) > RobotConstants.STICK_DEADBAND;

        if (gamepad1.dpadUpWasPressed()) {
            robot.shooter.bumpRpm(RobotConstants.RPM_TRIM_STEP);
        }
        if (gamepad1.dpadDownWasPressed()) {
            robot.shooter.bumpRpm(-RobotConstants.RPM_TRIM_STEP);
        }
        if (gamepad1.dpadLeftWasPressed()) {
            robot.turret.bumpTrim(-RobotConstants.TURRET_TRIM_STEP_DEG);
        }
        if (gamepad1.dpadRightWasPressed()) {
            robot.turret.bumpTrim(RobotConstants.TURRET_TRIM_STEP_DEG);
        }
        if (gamepad1.xWasPressed()) {
            robot.drive.zeroHeading();
            note = "Heading zeroed. Push the left stick the way you want field-forward.";
        }
        if (gamepad1.yWasPressed()) {
            nectarMode = !nectarMode;
        }
        if (gamepad1.leftStickButtonWasPressed()) {
            if (robot.turret.isHoming()) {
                robot.turret.cancelHome();
            } else {
                robot.turret.startHome();
            }
        }
        if (gamepad1.back && gamepad1.start && !defenseRequested) {
            defenseRequested = true;
            if (!robot.setDefenseReleased(true)) {
                note = "Defense latch did not move. ENABLE_DEFENSE_LATCH is off, or the positions are still 0.";
            }
        }

        if (gamepad1.bWasPressed()) {
            String blocked = Alliance.selected == null
                    ? "Pick an alliance in init before park assist."
                    : FieldWaypoints.blockedReason(Alliance.selected);
            if (blocked != null || !FieldWaypoints.isFilled(FieldWaypoints.PARK_X, FieldWaypoints.PARK_Y)) {
                parkAssist = false;
                note = "Park assist needs POSES_HAVE_BEEN_MEASURED and a measured park pose.";
            } else {
                robot.drive.followLine(FieldWaypoints.park(Alliance.selected));
                parkAssist = true;
                note = "Parking. Touch a stick to cancel.";
            }
        }
        if (parkAssist && (sticksActive || shoot || stageA || !robot.drive.isFollowing())) {
            parkAssist = false;
        }

        boolean stageAHasTarget = stageA && robot.turret.hasTarget();
        if (stageAHasTarget) {
            // Negative tx should turn the robot toward the tag. Flip STAGE_A_TURN_KP's sign on the field if it turns away.
            turn = Range.clip(
                    -robot.turret.getTx() * RobotConstants.STAGE_A_TURN_KP,
                    -RobotConstants.STAGE_A_MAX_TURN,
                    RobotConstants.STAGE_A_MAX_TURN);
        }

        if (!(parkAssist && robot.drive.isFollowing())) {
            robot.drive.teleop(forward, strafe, turn, shoot);
        }

        if (stageA) {
            robot.turret.setMode(Turret.AimMode.LOCK_REAR);
        } else {
            robot.turret.setMode(Turret.AimMode.AUTO_AIM);
        }

        double distance = robot.turret.distanceInchesOrZero();
        if (distance <= 0) {
            distance = RobotConstants.BENCH_SHOT_DISTANCE_IN;
        }
        robot.shooter.setDistanceInches(distance);

        boolean aimOk = !RobotConstants.REQUIRE_TURRET_ON_TARGET || robot.turret.onTarget();
        boolean slowOk = !RobotConstants.REQUIRE_ROBOT_SLOW
                || robot.drive.speedInPerSec() <= RobotConstants.SHOOT_MAX_SPEED_IN_PER_SEC;
        robot.shooter.setFireGate(aimOk, slowOk);

        if (shoot && robot.intake.getBallCount() > 0 && !robot.shooter.isBusy()) {
            robot.shooter.queueShots(1);
        }
        if (!shoot) {
            robot.shooter.clearQueue();
        }

        int fired = robot.shooter.getShotsFired();
        if (fired > seenShots) {
            robot.intake.adjustCount(-(fired - seenShots));
            seenShots = fired;
        }

        if (robot.shooter.isFeeding()) {
            robot.intake.commandFeed();
        } else if (gamepad1.right_trigger > 0.15) {
            robot.intake.commandIntake(gamepad1.right_trigger);
        } else if (gamepad1.left_trigger > 0.15) {
            robot.intake.commandSpit(gamepad1.left_trigger);
        } else {
            robot.intake.commandStop();
        }

        double remaining = RobotConstants.TELEOP_PERIOD_SECONDS - getRuntime();
        boolean flowerWindow = remaining <= RobotConstants.FLOWER_WINDOW_SECONDS_LEFT;
        // Hold our nectar out of the shooter for the whole nectar-mode period.
        // The placer, if it is installed, is the only thing that moves during the window.
        robot.intake.setHoldAllianceNectar(nectarMode);
        if (nectarMode && flowerWindow) {
            if (!robot.setNectarPlace(true)) {
                note = "Nectar mode is on, and the placer did not move. Enable it and set its servo positions.";
            }
        } else {
            robot.setNectarPlace(false);
        }

        robot.leds.setBallCount(robot.intake.getBallCount());
        robot.leds.setTurretLight(lightFor(shoot, aimOk));

        robot.update();
        rumble(forward, strafe, turn, shoot, remaining);

        telemetry.addLine(note);
        telemetry.addData("Match clock s left", "%.0f (opmode clock)", Math.max(0, remaining));
        if (stageA) {
            telemetry.addLine("Stage A: turret locked, robot is turning toward the target");
        }
        if (shoot && !robot.shooter.ready()) {
            telemetry.addLine("Shoot held: gate stays closed until RPM and aim are ready");
        }
        if (nectarMode) {
            telemetry.addLine(flowerWindow
                    ? "Nectar mode, flower window open"
                    : "Nectar mode armed. Placer stays stowed until 60 seconds remain.");
        }
        robot.addTelemetry(telemetry);
        telemetry.update();
    }

    @Override
    public void stop() {
        robot.stop();
    }

    private Leds.TurretLight lightFor(boolean shoot, boolean aimOk) {
        if (robot.intake.isRejecting()) {
            return Leds.TurretLight.REJECT;
        }
        if (robot.shooter.rpmReady() && aimOk && robot.intake.getBallCount() > 0) {
            return Leds.TurretLight.READY;
        }
        if (shoot || robot.shooter.getTargetRpm() > 0 || robot.turret.hasTarget()) {
            return Leds.TurretLight.WORKING;
        }
        return Leds.TurretLight.BLOCKED;
    }

    private void rumble(double forward, double strafe, double turn, boolean shoot, double remaining) {
        if (robot.intake.consumeRejectPulse()) {
            gamepad1.rumbleBlips(1);
        } else if (robot.intake.consumeFullPulse()) {
            gamepad1.rumbleBlips(2);
        }

        if (!flowerRumbled && remaining <= RobotConstants.FLOWER_WINDOW_SECONDS_LEFT && remaining > 0) {
            flowerRumbled = true;
            gamepad1.rumbleBlips(3);
        }
        if (!parkRumbled && remaining <= RobotConstants.PARK_REMINDER_SECONDS_LEFT && remaining > 0) {
            parkRumbled = true;
            gamepad1.rumbleBlips(3);
        }

        boolean pushing = Math.hypot(forward, strafe) > 0.2 || Math.abs(turn) > 0.2;
        boolean stuck = robot.drive.speedInPerSec() < 1.0;
        if (pushing && stuck && !shoot) {
            if (!pinTiming) {
                pinClock.reset();
                pinTiming = true;
                pinRumbled = false;
            } else if (!pinRumbled && pinClock.seconds() >= RobotConstants.PIN_REMINDER_SECONDS) {
                pinRumbled = true;
                gamepad1.rumble(800);
            }
        } else {
            pinTiming = false;
        }
    }
}
