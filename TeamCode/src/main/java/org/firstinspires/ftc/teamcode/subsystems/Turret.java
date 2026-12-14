package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Hardware;
import org.firstinspires.ftc.teamcode.RobotConstants;

import java.util.List;

/**
 * Turret aim. The error is the Limelight horizontal offset (tx), in degrees,
 * the same idea as the AprilTag bearing PD in the turret tutorial.
 *
 * <p>On target loss the motor holds the last encoder position when the
 * ticks-per-degree constant has been measured. Until then it brakes at the
 * angle it already has, which is the safe version of the same idea.
 * The tutorial stopped the motor and cleared the error; this one keeps the angle.
 *
 * <p>Homing drives slowly toward the magnetic zero switch, then zeros the encoder.
 * Software soft limits sit inside the planned physical hard stop and do nothing
 * until you measure ticks per degree. The physical stop is still the real safety.
 */
public class Turret {
    public enum AimMode { AUTO_AIM, LOCK_REAR, IDLE }

    private final DcMotorEx motor;
    private final DigitalChannel zeroSwitch;
    private final com.qualcomm.hardware.limelightvision.Limelight3A limelight;

    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime homeTimer = new ElapsedTime();

    private AimMode mode = AimMode.AUTO_AIM;
    private boolean homing;
    private boolean homed;
    private boolean homeFailed;
    private double trimDegrees;
    private double lastTx;
    private double lastTy;
    private boolean hasTarget;
    private double lastError;
    private int holdTicks;
    private boolean holdingLast;

    public Turret(HardwareMap hardwareMap) {
        motor = Hardware.get(hardwareMap, DcMotorEx.class, RobotConstants.TURRET);
        zeroSwitch = Hardware.get(hardwareMap, DigitalChannel.class, RobotConstants.TURRET_ZERO);
        limelight = Hardware.get(hardwareMap, com.qualcomm.hardware.limelightvision.Limelight3A.class,
                RobotConstants.LIMELIGHT);

        if (RobotConstants.REVERSE_TURRET) {
            motor.setDirection(DcMotorSimple.Direction.REVERSE);
        }
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        zeroSwitch.setMode(DigitalChannel.Mode.INPUT);

        limelight.pipelineSwitch(RobotConstants.LIMELIGHT_PIPELINE);
        limelight.start();
        loopTimer.reset();

        if (switchPressed()) {
            zeroEncoder();
            homed = true;
        }
    }

    public void setMode(AimMode mode) {
        this.mode = mode;
    }

    public AimMode getMode() {
        return mode;
    }

    public void startHome() {
        homing = true;
        homeFailed = false;
        homeTimer.reset();
    }

    public void cancelHome() {
        homing = false;
        motor.setPower(0);
    }

    public boolean isHoming() {
        return homing;
    }

    public boolean isHomed() {
        return homed;
    }

    public boolean homeFailed() {
        return homeFailed;
    }

    public void bumpTrim(double degrees) {
        trimDegrees += degrees;
    }

    public double getTrimDegrees() {
        return trimDegrees;
    }

    public boolean hasTarget() {
        return hasTarget;
    }

    public double getTx() {
        return lastTx;
    }

    /** True when the tag's horizontal error is inside the fire-gate tolerance. */
    public boolean onTarget() {
        return hasTarget && Math.abs(lastTx - trimDegrees) <= RobotConstants.TURRET_ON_TARGET_DEG;
    }

    /**
     * Inches to the target from the Limelight ty angle, or 0 when the camera and
     * target heights in {@link RobotConstants} are still unmeasured.
     */
    public double distanceInchesOrZero() {
        if (!hasTarget) {
            return 0;
        }
        double camera = RobotConstants.CAMERA_HEIGHT_IN;
        double target = RobotConstants.TARGET_HEIGHT_IN;
        if (camera <= 0 || target <= camera) {
            return 0;
        }
        double angle = Math.toRadians(lastTy + RobotConstants.CAMERA_PITCH_DEG);
        if (Math.abs(angle) < Math.toRadians(2) || Math.abs(angle) > Math.toRadians(80)) {
            return 0;
        }
        return (target - camera) / Math.tan(angle);
    }

    public void update() {
        readVision();
        if (homing) {
            runHome();
            return;
        }
        if (mode == AimMode.IDLE) {
            motor.setPower(0);
            return;
        }
        if (mode == AimMode.LOCK_REAR) {
            holdEncoderDegrees(0);
            return;
        }
        if (hasTarget) {
            holdingLast = false;
            runVisionPid();
        } else {
            holdLastPosition();
        }
    }

    public void stop() {
        homing = false;
        mode = AimMode.IDLE;
        motor.setPower(0);
        limelight.stop();
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Turret", "mode %s  homed %s  tx %.2f  trim %.1f  onTarget %s",
                homing ? "HOME" : mode, homed, lastTx, trimDegrees, onTarget());
        telemetry.addData("Turret deg", "%.1f", encoderDegrees());
        if (RobotConstants.TURRET_TICKS_PER_DEGREE <= 0) {
            telemetry.addLine("Turret soft limits off until TURRET_TICKS_PER_DEGREE is measured");
        }
        if (homeFailed) {
            telemetry.addLine("Turret home timed out. Check TURRET_HOME_SIGN and the switch.");
        }
        if (!hasTarget) {
            telemetry.addLine("No Limelight target. Turret is holding its last angle.");
        }
    }

    private void readVision() {
        hasTarget = false;
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) {
            return;
        }
        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        if (RobotConstants.HIVE_TAG_ID >= 0) {
            if (tags == null) {
                return;
            }
            for (LLResultTypes.FiducialResult tag : tags) {
                if (tag.getFiducialId() == RobotConstants.HIVE_TAG_ID) {
                    lastTx = tag.getTargetXDegrees();
                    lastTy = tag.getTargetYDegrees();
                    hasTarget = true;
                    return;
                }
            }
            return;
        }
        // An empty fiducial list means the packet is valid and there is no tag.
        // A null list means this pipeline did not report fiducials, so use tx.
        if (tags != null && tags.isEmpty()) {
            return;
        }
        lastTx = result.getTx();
        lastTy = result.getTy();
        hasTarget = true;
    }

    private void runVisionPid() {
        double dt = loopTimer.seconds();
        loopTimer.reset();
        double error = trimDegrees - lastTx;
        double derivative = 0;
        if (dt > 0.001 && dt < 0.5) {
            derivative = (error - lastError) / dt;
        }
        double power = 0;
        if (Math.abs(error) > RobotConstants.TURRET_DEADBAND_DEG) {
            power = error * RobotConstants.TURRET_KP + derivative * RobotConstants.TURRET_KD;
            power = Range.clip(power, -maxPower(), maxPower());
        }
        motor.setPower(applySoftLimit(power));
        lastError = error;
        holdTicks = motor.getCurrentPosition();
    }

    private void holdLastPosition() {
        if (!homed || RobotConstants.TURRET_TICKS_PER_DEGREE <= 0) {
            motor.setPower(0);
            return;
        }
        if (!holdingLast) {
            holdTicks = motor.getCurrentPosition();
            holdingLast = true;
        }
        double errorTicks = holdTicks - motor.getCurrentPosition();
        double power = Range.clip(errorTicks * RobotConstants.TURRET_HOLD_KP, -0.2, 0.2);
        motor.setPower(applySoftLimit(power));
    }

    private void holdEncoderDegrees(double degrees) {
        if (!homed || RobotConstants.TURRET_TICKS_PER_DEGREE <= 0) {
            // Already on the zero switch, or we cannot yet convert ticks to degrees.
            // Braking in place is the rear lock until the encoder scale is measured.
            motor.setPower(0);
            return;
        }
        double targetTicks = degrees * RobotConstants.TURRET_TICKS_PER_DEGREE;
        double errorTicks = targetTicks - motor.getCurrentPosition();
        double power = Range.clip(errorTicks * RobotConstants.TURRET_HOLD_KP, -maxPower(), maxPower());
        motor.setPower(applySoftLimit(power));
    }

    private void runHome() {
        if (switchPressed()) {
            zeroEncoder();
            homed = true;
            homing = false;
            homeFailed = false;
            motor.setPower(0);
            return;
        }
        if (homeTimer.seconds() > RobotConstants.TURRET_HOME_TIMEOUT_SECONDS) {
            homing = false;
            homeFailed = true;
            motor.setPower(0);
            return;
        }
        motor.setPower(RobotConstants.TURRET_HOME_POWER * RobotConstants.TURRET_HOME_SIGN);
    }

    private double applySoftLimit(double power) {
        if (!homed || RobotConstants.TURRET_TICKS_PER_DEGREE <= 0) {
            return power;
        }
        double degrees = encoderDegrees();
        if (degrees >= RobotConstants.TURRET_SOFT_LIMIT_DEG && power > 0) {
            return 0;
        }
        if (degrees <= -RobotConstants.TURRET_SOFT_LIMIT_DEG && power < 0) {
            return 0;
        }
        return power;
    }

    private double encoderDegrees() {
        if (RobotConstants.TURRET_TICKS_PER_DEGREE <= 0) {
            return 0;
        }
        return motor.getCurrentPosition() / RobotConstants.TURRET_TICKS_PER_DEGREE;
    }

    private double maxPower() {
        return RobotConstants.TURRET_GAINS_TUNED
                ? RobotConstants.TURRET_MAX_POWER_TUNED
                : RobotConstants.TURRET_MAX_POWER_UNTUNED;
    }

    private boolean switchPressed() {
        return zeroSwitch.getState() == RobotConstants.TURRET_ZERO_PRESSED_STATE;
    }

    private void zeroEncoder() {
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        holdTicks = 0;
        holdingLast = false;
    }
}
