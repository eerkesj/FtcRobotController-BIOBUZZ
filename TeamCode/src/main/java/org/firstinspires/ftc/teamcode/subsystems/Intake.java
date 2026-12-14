package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Hardware;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.BallKind;
import org.firstinspires.ftc.teamcode.util.Colors;

/**
 * Front roller plus the transfer and lift servos that move a ball into the turret.
 *
 * <p>Opposing nectar is reversed as soon as a mouth sensor sees it. The rules still
 * count a gripped ball as controlled, and repeating that in a match can be a card,
 * so this is a backstop: the driver should not drive into the other alliance's nectar.
 * A color webcam in front of the roller is the better layer. It is not wired here
 * because the camera model was not chosen. {@link #opponentVisibleAhead()} is the
 * hook for that pipeline.
 *
 * <p>The roller stops at 4 balls (G407). The count is a rising edge on the mouth
 * sensors, which will miss two balls that never let the sensor go empty. The SWYFT
 * Ranger was left out because its interface was not verified.
 */
public class Intake {
    private enum Command { STOP, INTAKE, SPIT, FEED }

    private final DcMotorEx roller;
    private final CRServo transfer;
    private final CRServo lift;
    private final NormalizedColorSensor mouthLeft;
    private final NormalizedColorSensor mouthRight;
    private final NormalizedColorSensor stage1;
    private final NormalizedColorSensor turretEntry;

    private Command command = Command.STOP;
    private double commandPower = 1.0;
    private Alliance alliance;
    private int ballCount;
    private boolean mouthWasFull;
    private boolean rejectLatched;
    private boolean rejectPulse;
    private boolean fullPulse;
    private boolean holdAllianceNectar;
    private BallKind mouthKind = BallKind.NONE;
    private BallKind turretKind = BallKind.NONE;

    public Intake(HardwareMap hardwareMap) {
        roller = Hardware.get(hardwareMap, DcMotorEx.class, RobotConstants.INTAKE);
        transfer = Hardware.get(hardwareMap, CRServo.class, RobotConstants.TRANSFER);
        lift = Hardware.get(hardwareMap, CRServo.class, RobotConstants.LIFT);
        mouthLeft = color(hardwareMap, RobotConstants.COLOR_MOUTH_LEFT);
        mouthRight = color(hardwareMap, RobotConstants.COLOR_MOUTH_RIGHT);
        stage1 = color(hardwareMap, RobotConstants.COLOR_STAGE1);
        turretEntry = color(hardwareMap, RobotConstants.COLOR_TURRET_ENTRY);

        if (RobotConstants.REVERSE_INTAKE) {
            roller.setDirection(DcMotorSimple.Direction.REVERSE);
        }
        roller.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        roller.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void setAlliance(Alliance alliance) {
        this.alliance = alliance;
    }

    public void setBallCount(int count) {
        ballCount = clampCount(count);
    }

    public int getBallCount() {
        return ballCount;
    }

    public void adjustCount(int delta) {
        int before = ballCount;
        ballCount = clampCount(ballCount + delta);
        if (before < RobotConstants.MAX_BALLS && ballCount >= RobotConstants.MAX_BALLS) {
            fullPulse = true;
        }
    }

    /** While true, an alliance-colored nectar stops the lift so it is not fed into the shooter. */
    public void setHoldAllianceNectar(boolean hold) {
        holdAllianceNectar = hold;
    }

    public BallKind getMouthKind() {
        return mouthKind;
    }

    public boolean isRejecting() {
        return rejectLatched;
    }

    /** True once per reject episode. TeleOp uses this for a single rumble. */
    public boolean consumeRejectPulse() {
        boolean pulse = rejectPulse;
        rejectPulse = false;
        return pulse;
    }

    /** True once when the count first reaches 4. */
    public boolean consumeFullPulse() {
        boolean pulse = fullPulse;
        fullPulse = false;
        return pulse;
    }

    public void commandIntake(double power) {
        command = Command.INTAKE;
        commandPower = Math.abs(power);
    }

    public void commandSpit(double power) {
        command = Command.SPIT;
        commandPower = Math.abs(power);
    }

    public void commandFeed() {
        command = Command.FEED;
        commandPower = 1.0;
    }

    public void commandStop() {
        command = Command.STOP;
    }

    public void update() {
        mouthKind = stronger(mouthLeft, mouthRight);
        turretKind = Colors.classify(turretEntry.getNormalizedColors(), alliance);
        boolean mouthFull = mouthKind != BallKind.NONE;
        boolean opponent = mouthKind == BallKind.OPPONENT_NECTAR || opponentVisibleAhead();

        if (command == Command.INTAKE && opponent) {
            if (!rejectLatched) {
                rejectLatched = true;
                rejectPulse = true;
            }
        } else if (!opponent) {
            rejectLatched = false;
        }

        if (command == Command.INTAKE && mouthFull && !mouthWasFull && !opponent && ballCount < RobotConstants.MAX_BALLS) {
            adjustCount(1);
        }
        mouthWasFull = mouthFull;

        double rollerPower = 0;
        double lanePower = 0;
        if (rejectLatched && command == Command.INTAKE) {
            rollerPower = -RobotConstants.REJECT_POWER;
            lanePower = -RobotConstants.REJECT_POWER;
        } else if (command == Command.INTAKE && ballCount >= RobotConstants.MAX_BALLS) {
            rollerPower = 0;
            lanePower = 0;
        } else if (command == Command.INTAKE) {
            rollerPower = commandPower;
            lanePower = commandPower;
        } else if (command == Command.SPIT) {
            rollerPower = -commandPower;
            lanePower = -commandPower;
        } else if (command == Command.FEED) {
            rollerPower = 0;
            lanePower = 1.0;
        }

        if (holdAllianceNectar && (mouthKind == BallKind.ALLIANCE_NECTAR || turretKind == BallKind.ALLIANCE_NECTAR)) {
            lanePower = Math.min(lanePower, 0);
        }

        roller.setPower(rollerPower);
        transfer.setPower(lanePower * RobotConstants.TRANSFER_POWER);
        lift.setPower(lanePower * RobotConstants.LIFT_POWER);
        command = Command.STOP;
    }

    public void stop() {
        commandStop();
        roller.setPower(0);
        transfer.setPower(0);
        lift.setPower(0);
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Balls", "%d / %d  mouth %s  turret %s",
                ballCount, RobotConstants.MAX_BALLS, mouthKind, turretKind);
        telemetry.addData("Alliance", alliance == null ? "not picked (reject off)" : alliance);
        if (rejectLatched) {
            telemetry.addLine("Rejecting opposing nectar");
        }
        if (ballCount >= RobotConstants.MAX_BALLS) {
            telemetry.addLine("Intake stopped: 4 balls");
        }
        // stage1 is read so a dead sensor shows up in bring-up. The count uses the mouth.
        BallKind stageKind = Colors.classify(stage1.getNormalizedColors(), alliance);
        telemetry.addData("Stage-1 color", stageKind);
    }

    /**
     * TODO(vision): return true when a color webcam sees opposing nectar in front
     * of the roller, before the roller grips it. Until that pipeline exists this
     * stays false and the mouth color sensors do the rejecting.
     */
    private boolean opponentVisibleAhead() {
        return false;
    }

    private BallKind stronger(NormalizedColorSensor a, NormalizedColorSensor b) {
        NormalizedRGBA left = a.getNormalizedColors();
        NormalizedRGBA right = b.getNormalizedColors();
        BallKind leftKind = Colors.classify(left, alliance);
        BallKind rightKind = Colors.classify(right, alliance);
        // Either mouth seeing the opponent is enough to reverse. G408 is the strict side.
        if (leftKind == BallKind.OPPONENT_NECTAR || rightKind == BallKind.OPPONENT_NECTAR) {
            return BallKind.OPPONENT_NECTAR;
        }
        if (leftKind == BallKind.ALLIANCE_NECTAR || rightKind == BallKind.ALLIANCE_NECTAR) {
            return BallKind.ALLIANCE_NECTAR;
        }
        if (leftKind == BallKind.UNSORTED || rightKind == BallKind.UNSORTED) {
            return BallKind.UNSORTED;
        }
        if (leftKind == BallKind.POLLEN_OR_OTHER || rightKind == BallKind.POLLEN_OR_OTHER) {
            return BallKind.POLLEN_OR_OTHER;
        }
        return BallKind.NONE;
    }

    private static NormalizedColorSensor color(HardwareMap hardwareMap, String name) {
        NormalizedColorSensor sensor = Hardware.get(hardwareMap, NormalizedColorSensor.class, name);
        sensor.setGain(RobotConstants.COLOR_GAIN);
        return sensor;
    }

    private static int clampCount(int count) {
        return Math.max(0, Math.min(RobotConstants.MAX_BALLS, count));
    }
}
