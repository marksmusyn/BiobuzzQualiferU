package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * BLUE Alliance 1-Tip Preload + Garden Autonomous OpMode (Pedro Pathing 3 + goBILDA Pinpoint).
 *
 * <p>Setup: Place robot with its back flush against the REAR perimeter wall (y = 144), centered
 * 36" from the Blue wall (just to the left of the Blue Garden), facing straight toward the Blue
 * Hive (-Y / 270 deg), pre-loaded with 4 Pollen.
 */
@Autonomous(name = "BioBuzz Auto - BLUE (Pedro)", group = "BioBuzz Auto")
public class BioBuzzAutoBlue extends BioBuzzAutoBase {
    public BioBuzzAutoBlue() {
        super(true);
    }
}
