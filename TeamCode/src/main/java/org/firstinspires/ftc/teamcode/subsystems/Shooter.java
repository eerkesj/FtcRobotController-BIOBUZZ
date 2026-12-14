package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Hardware;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.util.ShotMap;

import java.util.Iterator;

/**
 * Underhand flywheel. Two Spikes hold a target RPM with velocity PIDF.
 * The gate opens for one ball only when {@link #ready()} is true: RPM has been
 * inside the band, the turret (or stage-A aim) is on target, and — once you
 * turn the flag on — the robot is nearly stopped.
 *
 * <p>The state machine is the same shape as the flywheel tutorial
 * (hold, feed, reset). The wheel is a real velocity motor, and the gate
 * positions are servo units in {@link RobotConstants}, not the placeholder 90
 * from the servo example.
 */
public class Shooter {
    private enum State { HOLD, FEED, RESET }

    private final DcMotorEx left;
    private final DcMotorEx right;
    private final Servo lip;
    private final Servo gate;
    private final CRServo feed;
    private final VoltageSensor voltage;

    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime inBand = new ElapsedTime();

    private State state = State.HOLD;
    private double distanceInches;
    private double rpmTrim;
    private double targetRpm;
    private double lastTargetForBand = -1;
    private double appliedF = -1;
    private int shotsRemaining;
    private int shotsFired;
    private boolean turretOnTarget;
    private boolean robotSlowEnough;

    public Shooter(HardwareMap hardwareMap) {
        left = Hardware.get(hardwareMap, DcMotorEx.class, RobotConstants.FLYWHEEL_LEFT);
        right = Hardware.get(hardwareMap, DcMotorEx.class, RobotConstants.FLYWHEEL_RIGHT);
        lip = Hardware.get(hardwareMap, Servo.class, RobotConstants.LIP);
        gate = Hardware.get(hardwareMap, Servo.class, RobotConstants.GATE);
        feed = Hardware.get(hardwareMap, CRServo.class, RobotConstants.FEED);
        Iterator<VoltageSensor> batteries = hardwareMap.voltageSensor.iterator();
        voltage = batteries.hasNext() ? batteries.next() : null;

        if (RobotConstants.REVERSE_RIGHT_FLYWHEEL) {
            right.setDirection(DcMotorSimple.Direction.REVERSE);
        }
        for (DcMotorEx motor : new DcMotorEx[]{left, right}) {
            motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }
        gate.setPosition(RobotConstants.GATE_CLOSED);
        lip.setPosition(RobotConstants.LIP_STOW);
        feed.setPower(0);
        inBand.reset();
    }

    public void setDistanceInches(double inches) {
        distanceInches = inches;
    }

    public void bumpRpm(double delta) {
        rpmTrim += delta;
    }

    public double getRpmTrim() {
        return rpmTrim;
    }

    public double getTargetRpm() {
        return targetRpm;
    }

    /** Call every loop. The gate will not open while either argument is false. */
    public void setFireGate(boolean turretOnTarget, boolean robotSlowEnough) {
        this.turretOnTarget = turretOnTarget;
        this.robotSlowEnough = robotSlowEnough;
    }

    public void queueShots(int count) {
        if (count > 0) {
            shotsRemaining += count;
        }
    }

    public int getShotsRemaining() {
        return shotsRemaining;
    }

    public int getShotsFired() {
        return shotsFired;
    }

    /** Drop balls that have not started. A ball already in the gate still finishes. */
    public void clearQueue() {
        shotsRemaining = 0;
    }

    /** Close the gate now. Used on a timeout and when the opmode stops. */
    public void abort() {
        shotsRemaining = 0;
        state = State.HOLD;
        gate.setPosition(RobotConstants.GATE_CLOSED);
        feed.setPower(0);
    }

    public boolean isBusy() {
        return state != State.HOLD || shotsRemaining > 0;
    }

    /** True while the gate is open and the feed roller is pushing a ball. */
    public boolean isFeeding() {
        return state == State.FEED;
    }

    public boolean rpmReady() {
        return targetRpm > 0 && inBand.milliseconds() >= RobotConstants.FLYWHEEL_BAND_MS;
    }

    public boolean ready() {
        return rpmReady() && turretOnTarget && robotSlowEnough;
    }

    public double getRpm() {
        return rpmOf(left);
    }

    public void update() {
        double mapRpm = 0;
        if (distanceInches > 0) {
            ShotMap.Shot shot = ShotMap.POLLEN.lookup(distanceInches);
            mapRpm = shot.rpm;
            lip.setPosition(shot.lipPosition);
        }
        targetRpm = Math.max(0, mapRpm + rpmTrim);
        if (Math.abs(targetRpm - lastTargetForBand) > 1) {
            inBand.reset();
            lastTargetForBand = targetRpm;
        }

        applyVelocity();
        trackBand();

        switch (state) {
            case HOLD:
                gate.setPosition(RobotConstants.GATE_CLOSED);
                feed.setPower(0);
                if (shotsRemaining > 0 && ready()) {
                    shotsRemaining--;
                    shotsFired++;
                    gate.setPosition(RobotConstants.GATE_OPEN);
                    feed.setPower(RobotConstants.FEED_POWER);
                    stateTimer.reset();
                    state = State.FEED;
                }
                break;
            case FEED:
                gate.setPosition(RobotConstants.GATE_OPEN);
                feed.setPower(RobotConstants.FEED_POWER);
                if (stateTimer.seconds() >= RobotConstants.GATE_OPEN_SECONDS) {
                    gate.setPosition(RobotConstants.GATE_CLOSED);
                    feed.setPower(0);
                    stateTimer.reset();
                    state = State.RESET;
                }
                break;
            case RESET:
                gate.setPosition(RobotConstants.GATE_CLOSED);
                feed.setPower(0);
                if (stateTimer.seconds() >= RobotConstants.GATE_RESET_SECONDS) {
                    state = State.HOLD;
                }
                break;
            default:
                break;
        }
    }

    public void stop() {
        abort();
        left.setVelocity(0);
        right.setVelocity(0);
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Flywheel RPM", "target %.0f  left %.0f  right %.0f",
                targetRpm, rpmOf(left), rpmOf(right));
        telemetry.addData("RPM trim", "%.0f", rpmTrim);
        telemetry.addData("Shot distance in", "%.1f", distanceInches);
        telemetry.addData("Shooter", "%s  ready %s  queued %d  fired %d",
                state, ready(), shotsRemaining, shotsFired);
        if (targetRpm > 0 && !rpmReady()) {
            telemetry.addLine("Waiting on flywheel RPM band");
        }
        if (!turretOnTarget) {
            telemetry.addLine("Waiting on turret / aim");
        }
    }

    private void applyVelocity() {
        double volts = voltage == null ? 12.0 : voltage.getVoltage();
        double feedforward = RobotConstants.FLYWHEEL_F * (12.0 / Math.max(volts, 8.0));
        if (Math.abs(feedforward - appliedF) > 0.05) {
            PIDFCoefficients pidf = new PIDFCoefficients(RobotConstants.FLYWHEEL_P, 0, 0, feedforward);
            left.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
            right.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
            appliedF = feedforward;
        }
        double ticksPerSecond = targetRpm / 60.0 * RobotConstants.FLYWHEEL_TICKS_PER_REV;
        left.setVelocity(ticksPerSecond);
        right.setVelocity(ticksPerSecond);
    }

    private void trackBand() {
        double error = Math.abs(getRpm() - targetRpm);
        double allowed = RobotConstants.FLYWHEEL_RPM_BAND * targetRpm;
        if (targetRpm <= 0 || error > allowed) {
            inBand.reset();
        }
    }

    private static double rpmOf(DcMotorEx motor) {
        return motor.getVelocity() / RobotConstants.FLYWHEEL_TICKS_PER_REV * 60.0;
    }
}
