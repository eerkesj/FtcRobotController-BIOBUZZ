package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.util.Alliance;

/**
 * Blue side of {@link HiveAuto}. Edit poses in {@code util/FieldWaypoints.java},
 * not in this file. Red mirrors those same numbers.
 */
@Autonomous(name = "30392 Auto Blue Shoot Park", group = "30392")
public class AutoBlueShootPark extends HiveAuto {
    public AutoBlueShootPark() {
        super(Alliance.BLUE);
    }
}
