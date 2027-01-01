package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * RED Alliance 1-Tip Preload + Garden Autonomous OpMode (Pedro Pathing 3 + goBILDA Pinpoint).
 *
 * <p>Setup: Place robot with its back flush against the AUDIENCE perimeter wall (y = 0), centered
 * 36" from the Red wall (just to the right of the Red Garden), facing straight toward the Red Hive
 * (+Y / 90 deg), pre-loaded with 4 Pollen.
 */
@Autonomous(name = "BioBuzz Auto - RED (Pedro)", group = "BioBuzz Auto")
public class BioBuzzAutoRed extends BioBuzzAutoBase {
    public BioBuzzAutoRed() {
        super(false);
    }
}
