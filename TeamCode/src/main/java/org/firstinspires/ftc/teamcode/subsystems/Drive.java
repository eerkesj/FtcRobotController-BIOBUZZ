package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.api.Paths;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Pedro Pathing follower wrapper.
 *
 * <p>TeleOp: field-centric sticks, heading hold while you translate without rotating,
 * and a full position hold when both sticks are released or when a shot is requested.
 * The position hold uses Pedro's {@code hold}, which stays soft until the Foresight
 * gains in {@code pedro/Constants.java} are replaced with AutoTune output.
 *
 * <p>Auto: {@link #followLine} drives a straight Pedro path that starts where the
 * robot actually is and ends on the waypoint. When the path finishes, Pedro holds
 * that end pose (its default), which is what we want at a shooting spot.
 */
public class Drive {
    private final Follower follower;
    private final Controller headingHold = Controller.proportional(RobotConstants.HEADING_HOLD_KP);

    private boolean positionHoldLatched;
    private Pose positionHoldPose;
    private boolean headingLatched;
    private double heldHeadingRad;

    public Drive(HardwareMap hardwareMap) {
        follower = Constants.create(hardwareMap);
        follower.holdEnd.set(true);
        positionHoldPose = follower.pose();
    }

    public void update() {
        follower.update();
    }

    /**
     * @param forcePositionHold true while the driver is shooting, so a bump does not
     *                          move the shot pose. The pose is captured on the press.
     */
    public void teleop(double forward, double strafe, double turn, boolean forcePositionHold) {
        boolean translating = Math.hypot(forward, strafe) > RobotConstants.STICK_DEADBAND;
        boolean rotating = Math.abs(turn) > RobotConstants.STICK_DEADBAND;

        if (forcePositionHold || (!translating && !rotating)) {
            if (!positionHoldLatched) {
                positionHoldPose = follower.pose();
                positionHoldLatched = true;
            }
            headingLatched = false;
            follower.hold(positionHoldPose);
            return;
        }

        positionHoldLatched = false;
        DrivePowers field = ManualDrive.fieldCentric(forward, strafe, turn, follower.pose().heading());
        if (rotating) {
            headingLatched = false;
            heldHeadingRad = follower.pose().heading();
            follower.manual(field);
            return;
        }

        if (!headingLatched) {
            heldHeadingRad = follower.pose().heading();
            headingLatched = true;
        }
        DrivePowers locked = ManualDrive.headingLock(follower, headingHold, field, heldHeadingRad);
        double clippedTurn = Range.clip(locked.turn(),
                -RobotConstants.HEADING_HOLD_MAX_POWER, RobotConstants.HEADING_HOLD_MAX_POWER);
        follower.manual(new DrivePowers(locked.forward(), locked.strafe(), clippedTurn));
    }

    /** Straight line from the live pose to {@code destination}, heading included. */
    public void followLine(Pose destination) {
        positionHoldLatched = false;
        headingLatched = false;
        Pose here = follower.pose();
        if (here.distance(destination) < 0.5) {
            follower.hold(destination);
            return;
        }
        Path path;
        if (RobotConstants.SWAP_PATH_HEADING_ENDS) {
            path = Paths.line(here, destination).linear(destination, here);
        } else {
            path = Paths.line(here, destination).linear(here, destination);
        }
        follower.follow(path);
    }

    public boolean isFollowing() {
        return follower.following();
    }

    public void setPose(Pose pose) {
        follower.setPose(pose);
        positionHoldPose = pose;
        positionHoldLatched = false;
    }

    /** Call this when the driver presses X. Current heading becomes field forward. */
    public void zeroHeading() {
        follower.setHeading(0.0);
        heldHeadingRad = 0.0;
        headingLatched = false;
        positionHoldLatched = false;
    }

    public Pose pose() {
        return follower.pose();
    }

    /** Inches per second, as long as the Pinpoint distance unit stays inches. */
    public double speedInPerSec() {
        return follower.velocity().linSpeed();
    }

    public void stop() {
        follower.stop();
    }

    public void addTelemetry(Telemetry telemetry) {
        Pose pose = follower.pose();
        telemetry.addData("Pose", "x %.1f  y %.1f  hdg %.1f deg",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Speed in/s", "%.1f", speedInPerSec());
        telemetry.addData("Drive", follower.mode());
    }

}
