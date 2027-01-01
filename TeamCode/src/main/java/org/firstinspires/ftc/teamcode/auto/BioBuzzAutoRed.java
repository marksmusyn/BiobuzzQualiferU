package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * RED Alliance Autonomous OpMode using Pedro Pathing 3 + goBILDA Pinpoint odometry.
 *
 * <p>Setup: Place robot with its back flush against the RED perimeter wall, centered 24" from
 * the Audience wall (between the Red Garden and Red Flower), facing straight into the field (+X),
 * pre-loaded with 4 Pollen.
 */
@Autonomous(name = "BioBuzz Auto - RED (Pedro)", group = "BioBuzz Auto")
public class BioBuzzAutoRed extends BioBuzzAutoBase {
    public BioBuzzAutoRed() {
        super(false);
    }
}
