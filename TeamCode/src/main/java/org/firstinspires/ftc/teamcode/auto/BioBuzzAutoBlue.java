package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * BLUE Alliance Autonomous OpMode using Pedro Pathing 3 + goBILDA Pinpoint odometry.
 *
 * <p>Setup: Place robot with its back flush against the BLUE perimeter wall, centered 24" from
 * the Rear wall (between the Blue Garden and Blue Flower), facing straight into the field (-X),
 * pre-loaded with 4 Pollen.
 */
@Autonomous(name = "BioBuzz Auto - BLUE (Pedro)", group = "BioBuzz Auto")
public class BioBuzzAutoBlue extends BioBuzzAutoBase {
    public BioBuzzAutoBlue() {
        super(true);
    }
}
