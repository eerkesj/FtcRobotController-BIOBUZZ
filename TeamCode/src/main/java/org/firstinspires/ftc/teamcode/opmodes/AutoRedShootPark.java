package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.util.Alliance;

/**
 * Red side of {@link HiveAuto}. The path is the blue path mirrored across
 * {@code FieldWaypoints.FIELD_CENTER_X_IN}. Red will not drive until that
 * centerline is a measured number. Do not put a guessed centerline in.
 */
@Autonomous(name = "30392 Auto Red Shoot Park", group = "30392")
public class AutoRedShootPark extends HiveAuto {
    public AutoRedShootPark() {
        super(Alliance.RED);
    }
}
