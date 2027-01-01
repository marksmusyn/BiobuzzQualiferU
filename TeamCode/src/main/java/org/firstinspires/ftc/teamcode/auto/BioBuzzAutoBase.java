package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Shared Pedro Pathing 3 autonomous base for FTC 2026-2027 BIOBUZZ (1-Tip Preload + Garden,
 * Pollen-only, no Flower mechanism required).
 *
 * <p><b>Robot Geometry (used to calculate every wall &amp; Garden clearance):</b>
 * <ul>
 *   <li>Width (front with intake): 10.0 in (half-width = 5.0 in)</li>
 *   <li>Length (sides): 17.0 in (half-length = 8.5 in)</li>
 *   <li>Intake: 6.5 in wide, centered on the 10.0 in front face (1.75 in bumper on each side)</li>
 * </ul>
 *
 * <p><b>Why the Garden Sweep Faces the Wall (270 deg on Red / 90 deg on Blue):</b>
 * Because the 4 Garden Pollen sit touching the perimeter wall (centers 1.4 in from wall) and our
 * 10" wide robot has 1.75" of frame on each side of the centered 6.5" intake, driving parallel
 * to the wall would push balls with the side bumper. Facing straight into the wall at
 * {@code y = 9.3 in} puts the centered 6.5" intake face 0.8 in from the wall, directly over every
 * ball center as we strafe from {@code x = 20.5 in} to {@code x = 5.5 in}.
 *
 * <p><b>Field Symmetry (BIOBUZZ 144" x 144" Pedro Coordinates):</b>
 * All poses are authored for RED (stays strictly on Red's half x &lt; 72" per Rule G402).
 * BLUE rotates every pose 180 degrees around field center (72, 72) via
 * {@code PoseFactory.degrees().mirrorAroundPoint(72.0, 72.0)}.
 *
 * <p><b>Routine (8 Pollen into Initial Hive Cell = Guaranteed Tip):</b>
 * <ol>
 *   <li>Start with back flush on Audience wall (Red) / Rear wall (Blue) at (36.0, 8.5, 90 deg),
 *       legal under G304, pre-loaded with 4 Pollen and already facing the Hive.</li>
 *   <li>Drive 27" to aligned launch pose while pre-spinning the PIDF flywheel; launch 4 pre-loaded
 *       Pollen into the initially raised Hive Cell (4/8 Pollen).</li>
 *   <li>Face the Garden wall and strafe-sweep all 4 Garden Pollen into the centered 6.5" intake.</li>
 *   <li>Return straight to the same initial Hive Cell launch pose and launch all 4 Garden Pollen
 *       (8/8 Pollen total -&gt; guaranteed Hive Tip = +20 pts; toggleable via Gamepad 1 Y in INIT
 *       to shoot the Opposite Cell instead if Cycle 1 already tipped).</li>
 *   <li>Curve safely left of the A-frame to the Loading Zone edge without touching the wall for
 *       BOTH Leave (+3) and Auto Park (+5).</li>
 * </ol>
 */
public abstract class BioBuzzAutoBase extends OpMode {

    // ---- Robot Dimensions (inches) ----
    public static final double ROBOT_WIDTH_IN = 10.0;
    public static final double ROBOT_LENGTH_IN = 17.0;
    public static final double HALF_WIDTH_IN = ROBOT_WIDTH_IN / 2.0;    // 5.0 in
    public static final double HALF_LENGTH_IN = ROBOT_LENGTH_IN / 2.0;  // 8.5 in
    public static final double INTAKE_WIDTH_IN = 6.5;

    // ---- BIOBUZZ Field Geometry (inches, 144" x 144") ----
    public static final double FIELD_CENTER_IN = 72.0;
    public static final double RED_HIVE_X_IN = 59.25;

    // ---- Tunable Launch & Timing Constants ----
    /**
     * Set to 0.0 if the shooter launches out the front (intake side), or 180.0 if it launches
     * out the back.
     */
    public static double SHOOTER_HEADING_OFFSET_DEG = 0.0;

    /**
     * Y coordinate (inches from Audience wall on Red) to launch into the initial Audience Hive
     * Cell (Cell opening at y = 53.4 in). Lower = farther shot, higher = closer shot.
     */
    public static double SHOOT_INITIAL_Y_IN = 22.0;

    /**
     * Y coordinate (inches from Audience wall on Red) to launch into the opposite Rear Hive Cell
     * (Cell opening at y = 90.6 in) if toggled on via Gamepad 1 Y in INIT.
     */
    public static double SHOOT_OPPOSITE_Y_IN = 122.0;

    /**
     * Robot center Y while facing the Audience wall (270 deg) to sweep Red Garden.
     * Front intake edge sits at (GARDEN_SWEEP_Y_IN - 8.5) = 0.8 in from the wall, right over the
     * 2.8" Pollen ball centers (1.4 in from wall).
     */
    public static double GARDEN_SWEEP_Y_IN = HALF_LENGTH_IN + 0.8; // 9.3 in

    /** How long (seconds) to feed/shoot up to 4 Pollen once at launch pose. */
    public static double SHOOT_DURATION_SEC = 3.2;

    /** Brief dwell (seconds) at the end of the Garden strafe sweep so the 4th Pollen seats cleanly. */
    public static double GARDEN_END_DWELL_SEC = 0.6;

    /** Max time (seconds) allowed for any single path segment before advancing safely. */
    public static double PATH_TIMEOUT_SEC = 6.0;

    /**
     * Match elapsed time (seconds) at which Auto aborts remaining scoring cycles and heads
     * straight to Leave + Auto Park (30 s Auto total).
     */
    public static double FORCE_PARK_TIME_SEC = 25.5;

    // ---- Pre-Match Strategy Toggle (Gamepad 1 Y during INIT) ----
    /**
     * Default false: returns to the SAME initial Hive Cell to launch the 4 Garden Pollen
     * (4 preloads + 4 Garden = 8 Pollen total for a guaranteed Hive Tip).
     * Toggle to true (Gamepad 1 Y in INIT) to drive to the Opposite Cell instead.
     */
    private boolean secondCycleOppositeCell = false;
    private boolean lastGamepadY = false;

    private final boolean isBlue;

    private Follower follower;
    private BioBuzzMechanisms mechanisms;
    private PoseFactory poses;

    // ---- Key Poses ----
    private Pose startPose;
    private Pose shootInitialPose;
    private Pose gardenEntryPose;
    private Pose gardenSweepStartPose;
    private Pose gardenSweepEndPose;
    private Pose gardenPullOffPose;
    private Pose shootOppositePose;
    private Pose parkPose;

    // ---- Paths ----
    private Path startToShoot1;
    private Path shoot1ToGardenEntry;
    private Path gardenEntryToWall;
    private Path gardenStrafeSweep;
    private Path gardenEndToPullOff;
    private Path pullOffToShoot2Opposite;
    private Path pullOffToShoot2Initial;
    private Path shootOppositeToPark;
    private Path shootInitialToPark;

    // ---- State Machine ----
    private enum AutoState {
        DRIVE_TO_SHOOT_1,
        SHOOT_1,
        DRIVE_TO_GARDEN_ENTRY,
        DIP_INTO_GARDEN,
        SWEEP_GARDEN,
        GARDEN_DWELL,
        PULL_OFF_GARDEN,
        DRIVE_TO_SHOOT_2,
        SHOOT_2,
        DRIVE_TO_PARK,
        DONE
    }

    private AutoState state = AutoState.DRIVE_TO_SHOOT_1;
    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime matchTimer = new ElapsedTime();

    protected BioBuzzAutoBase(boolean isBlue) {
        this.isBlue = isBlue;
    }

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        mechanisms = new BioBuzzMechanisms(hardwareMap);

        // BIOBUZZ has 180-degree rotational symmetry around field center (72, 72)
        poses = isBlue
                ? PoseFactory.degrees().mirrorAroundPoint(FIELD_CENTER_IN, FIELD_CENTER_IN)
                : PoseFactory.degrees();

        buildPoses();
        buildPaths();

        follower.setPose(startPose);
        follower.update();

        telemetry.addData("Alliance", isBlue ? "BLUE" : "RED");
        telemetry.addData("Mode", "1-Tip Preload + Garden (Pollen only)");
        telemetry.addData("Status", "Initialized - Ready");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        // Pre-match toggle for Cycle 2 target Cell on Gamepad 1 Y
        if (gamepad1.y && !lastGamepadY) {
            secondCycleOppositeCell = !secondCycleOppositeCell;
        }
        lastGamepadY = gamepad1.y;

        follower.update();

        telemetry.addData("Alliance", isBlue ? "BLUE (180 deg rotated)" : "RED");
        telemetry.addData("Routine", "4 Preload + 4 Garden = 8 Pollen Tip + Leave/Park");
        telemetry.addData("Garden Shot Target [G1 Y]",
                secondCycleOppositeCell ? "OPPOSITE CELL (post-tip)" : "SAME INITIAL CELL (8 Pollen Tip)");
        telemetry.addData("Start Pose", "(%.1f, %.1f, %.1f deg)",
                startPose.x(), startPose.y(), Math.toDegrees(startPose.heading()));
        telemetry.addData("Pinpoint Pose", "(%.1f, %.1f, %.1f deg)",
                follower.pose().x(), follower.pose().y(), Math.toDegrees(follower.pose().heading()));
        telemetry.update();
    }

    @Override
    public void start() {
        matchTimer.reset();
        stateTimer.reset();

        // Re-lock starting pose at START in case robot was nudged while waiting
        follower.setPose(startPose);
        follower.update();

        enterState(AutoState.DRIVE_TO_SHOOT_1);
    }

    @Override
    public void loop() {
        follower.update();

        // Safety time guard: guarantee Leave (+3) + Auto Park (+5) before the 30s buzzer
        if (matchTimer.seconds() >= FORCE_PARK_TIME_SEC
                && state != AutoState.DRIVE_TO_PARK
                && state != AutoState.DONE) {
            enterState(AutoState.DRIVE_TO_PARK);
        }

        switch (state) {
            case DRIVE_TO_SHOOT_1:
                mechanisms.setState(BioBuzzMechanisms.State.PRESPIN);
                if (isPathDone()) {
                    enterState(AutoState.SHOOT_1);
                }
                break;

            case SHOOT_1:
                mechanisms.setState(BioBuzzMechanisms.State.SHOOT);
                if (stateTimer.seconds() >= SHOOT_DURATION_SEC) {
                    enterState(AutoState.DRIVE_TO_GARDEN_ENTRY);
                }
                break;

            case DRIVE_TO_GARDEN_ENTRY:
                mechanisms.setState(BioBuzzMechanisms.State.IDLE);
                if (isPathDone()) {
                    enterState(AutoState.DIP_INTO_GARDEN);
                }
                break;

            case DIP_INTO_GARDEN:
                mechanisms.setState(BioBuzzMechanisms.State.INTAKE);
                if (isPathDone()) {
                    enterState(AutoState.SWEEP_GARDEN);
                }
                break;

            case SWEEP_GARDEN:
                mechanisms.setState(BioBuzzMechanisms.State.INTAKE);
                if (isPathDone()) {
                    enterState(AutoState.GARDEN_DWELL);
                }
                break;

            case GARDEN_DWELL:
                mechanisms.setState(BioBuzzMechanisms.State.INTAKE);
                if (stateTimer.seconds() >= GARDEN_END_DWELL_SEC) {
                    enterState(AutoState.PULL_OFF_GARDEN);
                }
                break;

            case PULL_OFF_GARDEN:
                // Keep intake spinning briefly while pulling off the corner and starting flywheel prespin
                mechanisms.setState(BioBuzzMechanisms.State.INTAKE_AND_PRESPIN);
                if (isPathDone()) {
                    enterState(AutoState.DRIVE_TO_SHOOT_2);
                }
                break;

            case DRIVE_TO_SHOOT_2:
                mechanisms.setState(BioBuzzMechanisms.State.PRESPIN);
                if (isPathDone()) {
                    enterState(AutoState.SHOOT_2);
                }
                break;

            case SHOOT_2:
                mechanisms.setState(BioBuzzMechanisms.State.SHOOT);
                if (stateTimer.seconds() >= SHOOT_DURATION_SEC) {
                    enterState(AutoState.DRIVE_TO_PARK);
                }
                break;

            case DRIVE_TO_PARK:
                mechanisms.setState(BioBuzzMechanisms.State.IDLE);
                if (isPathDone()) {
                    enterState(AutoState.DONE);
                }
                break;

            case DONE:
                mechanisms.setState(BioBuzzMechanisms.State.IDLE);
                break;
        }

        mechanisms.update();

        Pose cur = follower.pose();
        telemetry.addData("Alliance", isBlue ? "BLUE" : "RED");
        telemetry.addData("State", state);
        telemetry.addData("Match Time", "%.1f s", matchTimer.seconds());
        telemetry.addData("Pose", "X=%.1f Y=%.1f H=%.1f deg",
                cur.x(), cur.y(), Math.toDegrees(cur.heading()));
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.addData("Launcher TPS", "%.0f / %.0f (%s)",
                mechanisms.getLauncherVelocity(),
                BioBuzzMechanisms.LAUNCHER_TARGET_VELOCITY,
                mechanisms.isLauncherAtSpeed() ? "READY" : "SPINNING");
        telemetry.update();
    }

    @Override
    public void stop() {
        if (follower != null) {
            follower.stop();
        }
        if (mechanisms != null) {
            mechanisms.stopAll();
        }
    }

    private void buildPoses() {
        // 1. Fast Audience-wall start (legal under G304):
        //    Back flush on Audience wall (y = 0 -> center y = 8.5 in), x = 36.0 in
        //    (cleanly right of Red Garden [0, 23], well left of midline x = 72, already facing Hive).
        startPose = poses.of(36.0, HALF_LENGTH_IN, 90.0);

        // 2. Cycle 1 launch pose facing straight into initially raised Audience Hive Cell
        //    (Red Audience Cell opening at x = 59.25, y = 53.4).
        shootInitialPose = poses.of(RED_HIVE_X_IN, SHOOT_INITIAL_Y_IN, 90.0 + SHOOTER_HEADING_OFFSET_DEG);

        // 3. Red Garden wall-facing sweep poses (4 Pollen at x = 2.88, 8.63, 14.38, 20.13; y = 1.48):
        //    Facing 270 deg points the 6.5" centered front intake straight at the Audience wall.
        //    Sweeping x = 20.5 -> 5.5 keeps 0.5" side clearance from Red wall (x = 0) while the
        //    6.5" intake spans x = 2.25" to 23.75" across all 4 Pollen!
        gardenEntryPose = poses.of(20.5, 13.5, 270.0);
        gardenSweepStartPose = poses.of(20.5, GARDEN_SWEEP_Y_IN, 270.0);
        gardenSweepEndPose = poses.of(HALF_WIDTH_IN + 0.5, GARDEN_SWEEP_Y_IN, 270.0); // x = 5.5 in
        gardenPullOffPose = poses.of(12.0, 22.0, 270.0);

        // 4. Cycle 2 launch pose facing straight into newly raised Opposite (Rear) Hive Cell
        //    (Red Rear Cell opening at x = 59.25, y = 90.6).
        shootOppositePose = poses.of(RED_HIVE_X_IN, SHOOT_OPPOSITE_Y_IN, 270.0 + SHOOTER_HEADING_OFFSET_DEG);

        // 5. Leave (+3) + Auto Park (+5) pose:
        //    Red Loading Zone is x = [0, 11.0], y = [96.5, 119.5].
        //    At (17.0, 108.0, 180 deg), robot spans x = [8.5, 25.5]: 2.5" inside Loading Zone
        //    AND 8.5" completely clear of the Red perimeter wall (x = 0)!
        parkPose = poses.of(17.0, 108.0, 180.0);
    }

    private void buildPaths() {
        // Start -> Cycle 1 Launch (short 27" diagonal slide, already facing 90 deg!)
        startToShoot1 = line(startPose, shootInitialPose)
                .linear(startPose, shootInitialPose);

        // Cycle 1 Launch -> Garden Entry (rotates from 90 deg to face Audience wall at 270 deg)
        shoot1ToGardenEntry = curve(shootInitialPose, poses.of(38.0, 24.0, 180.0), gardenEntryPose)
                .linear(shootInitialPose, gardenEntryPose);

        // Dip straight into Garden row -> Strafe across all 4 Pollen -> Pull off corner
        gardenEntryToWall = line(gardenEntryPose, gardenSweepStartPose)
                .constant(gardenSweepStartPose);
        gardenStrafeSweep = line(gardenSweepStartPose, gardenSweepEndPose)
                .constant(gardenSweepEndPose);
        gardenEndToPullOff = line(gardenSweepEndPose, gardenPullOffPose)
                .constant(gardenPullOffPose);

        // Pull-Off -> Cycle 2 Launch into Opposite Cell (curves safely left of Red A-frame at x=47.3)
        pullOffToShoot2Opposite = curve(
                gardenPullOffPose,
                poses.of(26.0, 64.0, 270.0),
                poses.of(34.0, 118.0, 270.0),
                shootOppositePose
        ).linear(gardenPullOffPose, shootOppositePose);

        // Alternative Cycle 2 Launch back into Initial Cell (backup Tip #1 if toggled via G1 Y)
        pullOffToShoot2Initial = line(gardenPullOffPose, shootInitialPose)
                .linear(gardenPullOffPose, shootInitialPose);

        // Cycle 2 Launch -> Leave + Auto Park
        shootOppositeToPark = line(shootOppositePose, parkPose)
                .linear(shootOppositePose, parkPose);

        shootInitialToPark = curve(
                shootInitialPose,
                poses.of(28.0, 44.0, 135.0),
                poses.of(28.0, 84.0, 180.0),
                parkPose
        ).linear(shootInitialPose, parkPose);
    }

    private void enterState(AutoState next) {
        state = next;
        stateTimer.reset();

        switch (next) {
            case DRIVE_TO_SHOOT_1:
                follower.follow(startToShoot1);
                break;

            case SHOOT_1:
                follower.hold(shootInitialPose);
                break;

            case DRIVE_TO_GARDEN_ENTRY:
                follower.follow(shoot1ToGardenEntry);
                break;

            case DIP_INTO_GARDEN:
                follower.follow(gardenEntryToWall);
                break;

            case SWEEP_GARDEN:
                follower.follow(gardenStrafeSweep);
                break;

            case GARDEN_DWELL:
                follower.hold(gardenSweepEndPose);
                break;

            case PULL_OFF_GARDEN:
                follower.follow(gardenEndToPullOff);
                break;

            case DRIVE_TO_SHOOT_2:
                follower.follow(secondCycleOppositeCell ? pullOffToShoot2Opposite : pullOffToShoot2Initial);
                break;

            case SHOOT_2:
                follower.hold(secondCycleOppositeCell ? shootOppositePose : shootInitialPose);
                break;

            case DRIVE_TO_PARK:
                Pose current = follower.pose();
                if (current.distance(shootOppositePose) < 8.0) {
                    follower.follow(shootOppositeToPark);
                } else if (current.distance(shootInitialPose) < 8.0) {
                    follower.follow(shootInitialToPark);
                } else {
                    Pose safeCorridor = poses.of(28.0, 72.0, 180.0);
                    Path emergencyPark = curve(current, safeCorridor, parkPose)
                            .linear(current, parkPose);
                    follower.follow(emergencyPark);
                }
                break;

            case DONE:
                follower.hold(parkPose);
                break;
        }
    }

    private boolean isPathDone() {
        return !follower.isBusy() || stateTimer.seconds() >= PATH_TIMEOUT_SEC;
    }
}
