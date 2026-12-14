package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.subsystems.Leds;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.FieldWaypoints;

import java.util.ArrayList;
import java.util.List;

/**
 * Shared auto for both alliances.
 *
 * <p>Sequence, once {@link FieldWaypoints} is filled in:
 * shoot 4 preloaded pollen, drive to a flower and collect, drive to the other
 * side of the hive and shoot, optionally collect a second flower and shoot,
 * then three tip attempts, then park. Red uses the same constants as blue,
 * mirrored when the centerline constant is set.
 *
 * <p>Legs whose pose is still 0, 0 are skipped. Shot distances of 0 skip the
 * shot. Nothing here drives to a made-up hive coordinate.
 *
 * <p>The tip itself is {@link #runTip}. That method does not move the robot.
 * The scoring mechanic was not verified against the game manual, so this file
 * does not invent one. Write the real action there, and return true when it
 * is finished.
 */
public abstract class HiveAuto extends OpMode {
    private enum State {
        BLOCKED,
        HOME_TURRET,
        DRIVE_PRELOAD,
        SHOOT_PRELOAD,
        DRIVE_FLOWER_1,
        INTAKE_FLOWER_1,
        DRIVE_OTHER_SIDE,
        SHOOT_OTHER_SIDE,
        DRIVE_FLOWER_2,
        INTAKE_FLOWER_2,
        DRIVE_FLOWER_2_SHOT,
        SHOOT_FLOWER_2,
        DRIVE_TIP_1,
        TIP_1,
        DRIVE_TIP_2,
        TIP_2,
        DRIVE_TIP_3,
        TIP_3,
        DRIVE_PARK,
        DONE
    }

    private final Alliance alliance;
    private Robot robot;
    private State state = State.BLOCKED;
    private boolean motionCommanded;
    private boolean shotsQueued;
    private int shotsAtStateStart;
    private int shotsWanted;
    private int seenShots;
    private final boolean[] tipNoted = new boolean[4];
    private final List<String> warnings = new ArrayList<String>();
    private final ElapsedTime stateTimer = new ElapsedTime();

    protected HiveAuto(Alliance alliance) {
        this.alliance = alliance;
    }

    @Override
    public void init() {
        Alliance.selected = alliance;
        robot = new Robot(hardwareMap);
        robot.intake.setAlliance(alliance);
        robot.intake.setBallCount(RobotConstants.AUTO_PRELOAD_COUNT);
        robot.drive.setPose(FieldWaypoints.start(alliance));
        seenShots = 0;

        String blocked = FieldWaypoints.blockedReason(alliance);
        if (blocked != null) {
            warnings.add(blocked);
            state = State.BLOCKED;
        } else if (RobotConstants.HOME_TURRET_AT_AUTO_START) {
            robot.turret.startHome();
            state = State.HOME_TURRET;
        } else {
            state = State.DRIVE_PRELOAD;
        }
        stateTimer.reset();
    }

    @Override
    public void init_loop() {
        telemetry.addData("Auto", alliance);
        String blocked = FieldWaypoints.blockedReason(alliance);
        if (blocked != null) {
            telemetry.addLine(blocked);
        } else {
            telemetry.addLine("Waypoints accepted. Place the robot on the start pose, then press Play.");
            if (alliance == Alliance.RED && !FieldWaypoints.MIRROR_RED_FROM_BLUE) {
                telemetry.addLine("Red is using the blue numbers as-is. MIRROR_RED_FROM_BLUE is false.");
            }
        }
        telemetry.update();
    }

    @Override
    public void start() {
        stateTimer.reset();
    }

    @Override
    public void loop() {
        int fired = robot.shooter.getShotsFired();
        if (fired > seenShots) {
            robot.intake.adjustCount(-(fired - seenShots));
            seenShots = fired;
        }

        switch (state) {
            case BLOCKED:
                robot.turret.setMode(Turret.AimMode.IDLE);
                robot.intake.commandStop();
                robot.shooter.setDistanceInches(0);
                robot.shooter.clearQueue();
                break;
            case HOME_TURRET:
                if (!robot.turret.isHoming()) {
                    if (robot.turret.homeFailed()) {
                        warn("Turret home did not see the zero switch. Continuing with the power cap.");
                    }
                    setState(State.DRIVE_PRELOAD);
                }
                break;
            case DRIVE_PRELOAD:
                aim();
                driveTo(FieldWaypoints.preloadShot(alliance), FieldWaypoints.PRELOAD_SHOT_X,
                        FieldWaypoints.PRELOAD_SHOT_Y, State.SHOOT_PRELOAD);
                break;
            case SHOOT_PRELOAD:
                aim();
                shoot(FieldWaypoints.PRELOAD_SHOT_DISTANCE_IN, RobotConstants.AUTO_PRELOAD_COUNT,
                        State.DRIVE_FLOWER_1);
                break;
            case DRIVE_FLOWER_1:
                aim();
                driveTo(FieldWaypoints.flower1(alliance), FieldWaypoints.FLOWER_1_X,
                        FieldWaypoints.FLOWER_1_Y, State.INTAKE_FLOWER_1);
                break;
            case INTAKE_FLOWER_1:
                if (!FieldWaypoints.isFilled(FieldWaypoints.FLOWER_1_X, FieldWaypoints.FLOWER_1_Y)) {
                    setState(State.DRIVE_OTHER_SIDE);
                    break;
                }
                aim();
                collect(State.DRIVE_OTHER_SIDE);
                break;
            case DRIVE_OTHER_SIDE:
                aim();
                driveTo(FieldWaypoints.otherSide(alliance), FieldWaypoints.OTHER_SIDE_X,
                        FieldWaypoints.OTHER_SIDE_Y, State.SHOOT_OTHER_SIDE);
                break;
            case SHOOT_OTHER_SIDE:
                aim();
                shoot(FieldWaypoints.OTHER_SIDE_SHOT_DISTANCE_IN, robot.intake.getBallCount(),
                        FieldWaypoints.COLLECT_SECOND_FLOWER ? State.DRIVE_FLOWER_2 : State.DRIVE_TIP_1);
                break;
            case DRIVE_FLOWER_2:
                aim();
                driveTo(FieldWaypoints.flower2(alliance), FieldWaypoints.FLOWER_2_X,
                        FieldWaypoints.FLOWER_2_Y, State.INTAKE_FLOWER_2);
                break;
            case INTAKE_FLOWER_2:
                if (!FieldWaypoints.isFilled(FieldWaypoints.FLOWER_2_X, FieldWaypoints.FLOWER_2_Y)) {
                    setState(State.DRIVE_FLOWER_2_SHOT);
                    break;
                }
                aim();
                collect(State.DRIVE_FLOWER_2_SHOT);
                break;
            case DRIVE_FLOWER_2_SHOT:
                aim();
                driveTo(FieldWaypoints.flower2Shot(alliance), FieldWaypoints.FLOWER_2_SHOT_X,
                        FieldWaypoints.FLOWER_2_SHOT_Y, State.SHOOT_FLOWER_2);
                break;
            case SHOOT_FLOWER_2:
                aim();
                shoot(FieldWaypoints.FLOWER_2_SHOT_DISTANCE_IN, robot.intake.getBallCount(), State.DRIVE_TIP_1);
                break;
            case DRIVE_TIP_1:
                aim();
                driveTo(FieldWaypoints.tip1(alliance), FieldWaypoints.TIP_1_X, FieldWaypoints.TIP_1_Y, State.TIP_1);
                break;
            case TIP_1:
                tip(1, State.DRIVE_TIP_2);
                break;
            case DRIVE_TIP_2:
                aim();
                driveTo(FieldWaypoints.tip2(alliance), FieldWaypoints.TIP_2_X, FieldWaypoints.TIP_2_Y, State.TIP_2);
                break;
            case TIP_2:
                tip(2, State.DRIVE_TIP_3);
                break;
            case DRIVE_TIP_3:
                aim();
                driveTo(FieldWaypoints.tip3(alliance), FieldWaypoints.TIP_3_X, FieldWaypoints.TIP_3_Y, State.TIP_3);
                break;
            case TIP_3:
                tip(3, State.DRIVE_PARK);
                break;
            case DRIVE_PARK:
                robot.turret.setMode(Turret.AimMode.IDLE);
                robot.intake.commandStop();
                driveTo(FieldWaypoints.park(alliance), FieldWaypoints.PARK_X, FieldWaypoints.PARK_Y, State.DONE);
                break;
            case DONE:
                robot.turret.setMode(Turret.AimMode.IDLE);
                robot.intake.commandStop();
                robot.shooter.setDistanceInches(0);
                break;
            default:
                break;
        }

        robot.leds.setBallCount(robot.intake.getBallCount());
        robot.leds.setTurretLight(robot.shooter.ready() ? Leds.TurretLight.READY : Leds.TurretLight.WORKING);
        robot.update();

        telemetry.addData("Auto", "%s  %s", alliance, state);
        for (String warning : warnings) {
            telemetry.addLine(warning);
        }
        robot.addTelemetry(telemetry);
        telemetry.update();
    }

    @Override
    public void stop() {
        if (robot != null) {
            robot.stop();
        }
    }

    /**
     * TODO(tip): write the real tip here.
     *
     * <p>What a "tip" requires physically was not in the material this code was
     * written from (the arena section of the manual was not available, and this
     * file will not guess). Return true when the action is done. Return false
     * to stay in this state for another loop.
     *
     * <p>The placeholder returns true immediately and commands no motors, no
     * servos, and no path. The three tip states still exist so the sequence is
     * ready for the real action. If a tip turns out to be "score enough pollen",
     * call the shooter from here. If it is a mechanism, command that mechanism.
     *
     * @param tipNumber 1, 2, or 3
     */
    protected boolean runTip(int tipNumber) {
        return true;
    }

    private void aim() {
        robot.turret.setMode(Turret.AimMode.AUTO_AIM);
    }

    private void driveTo(Pose destination, double rawX, double rawY, State next) {
        robot.shooter.setDistanceInches(0);
        robot.shooter.clearQueue();
        if (!FieldWaypoints.isFilled(rawX, rawY)) {
            warn("Skipped the drive into " + next + ": that pose is still 0, 0 in FieldWaypoints.");
            setState(next);
            return;
        }
        if (!motionCommanded) {
            if (robot.drive.pose().distance(destination) < 1.0) {
                setState(next);
                return;
            }
            robot.drive.followLine(destination);
            motionCommanded = true;
            return;
        }
        if (!robot.drive.isFollowing()) {
            setState(next);
        }
    }

    private void shoot(double distanceInches, int balls, State next) {
        if (!shotsQueued) {
            if (distanceInches <= 0 || balls <= 0) {
                warn(distanceInches <= 0
                        ? "Skipped the shot before " + next + ": the shot distance in FieldWaypoints is still 0."
                        : "Skipped the shot before " + next + ": ball count is 0.");
                setState(next);
                return;
            }
            shotsWanted = balls;
            shotsAtStateStart = robot.shooter.getShotsFired();
            robot.shooter.queueShots(shotsWanted);
            shotsQueued = true;
        }
        robot.shooter.setDistanceInches(distanceInches);
        boolean aimOk = !RobotConstants.REQUIRE_TURRET_ON_TARGET || robot.turret.onTarget();
        boolean slowOk = !RobotConstants.REQUIRE_ROBOT_SLOW
                || robot.drive.speedInPerSec() <= RobotConstants.SHOOT_MAX_SPEED_IN_PER_SEC;
        robot.shooter.setFireGate(aimOk, slowOk);
        int firedHere = robot.shooter.getShotsFired() - shotsAtStateStart;
        if (firedHere >= shotsWanted && !robot.shooter.isBusy()) {
            setState(next);
            return;
        }
        if (stateTimer.seconds() >= RobotConstants.SHOOT_TIMEOUT_SECONDS) {
            robot.shooter.abort();
            warn("Shot timed out before " + next + ". RPM and aim were not both ready. Gate closed.");
            setState(next);
        }
    }

    private void collect(State next) {
        robot.shooter.setDistanceInches(0);
        robot.shooter.clearQueue();
        if (robot.intake.getBallCount() >= RobotConstants.MAX_BALLS) {
            robot.intake.commandStop();
            warn("Flower intake skipped the roller: the robot already holds 4 balls.");
            setState(next);
            return;
        }
        robot.intake.commandIntake(1.0);
        if (stateTimer.seconds() >= FieldWaypoints.FLOWER_INTAKE_SECONDS) {
            robot.intake.commandStop();
            setState(next);
        }
    }

    private void tip(int number, State next) {
        robot.shooter.setDistanceInches(0);
        robot.shooter.clearQueue();
        if (!tipNoted[number]) {
            tipNoted[number] = true;
            warn("TODO(tip) " + number + ": runTip() did not move the robot. Write the mechanic in HiveAuto.runTip().");
        }
        if (runTip(number)) {
            setState(next);
        }
    }

    private void setState(State next) {
        state = next;
        motionCommanded = false;
        shotsQueued = false;
        stateTimer.reset();
    }

    private void warn(String message) {
        if (!warnings.contains(message)) {
            warnings.add(message);
        }
    }
}
