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
 * Shared Pedro Pathing 3 autonomous base for FTC 2026-2027 BIOBUZZ.
 *
 * <p><b>Robot Geometry (used to calculate every wall &amp; Flower clearance):</b>
 * <ul>
 *   <li>Width (front with intake): 10.0 in (half-width = 5.0 in)</li>
 *   <li>Length (sides): 17.0 in (half-length = 8.5 in)</li>
 *   <li>Intake: 6.5 in wide, centered on the 10.0 in front face</li>
 * </ul>
 *
 * <p><b>Field Symmetry (BIOBUZZ 144" x 144" Pedro Coordinates):</b>
 * All poses are authored for the RED alliance (origin (0, 0) at Red-Audience corner, +X toward
 * Blue wall, +Y toward Rear wall). Because BIOBUZZ is 180-degree rotationally symmetric around
 * field center (72, 72), BLUE automatically rotates every pose via
 * {@code PoseFactory.degrees().mirrorAroundPoint(72.0, 72.0)}.
 *
 * <p><b>Routine:</b>
 * <ol>
 *   <li>Start flush against alliance wall (legal under G304), pre-loaded with 4 Pollen.</li>
 *   <li>Drive to aligned launch pose while pre-spinning the PIDF flywheel; launch 4 Pollen into
 *       the initially raised Hive Cell (starts with 3 Nectar -> Tips Hive for +20 pts).</li>
 *   <li>Drive to the alliance Flower (default) or Garden to intake up to 4 more Pollen using the
 *       centered 6.5" front intake.</li>
 *   <li>Drive back to launch pose (either initial Cell to guarantee the Tip, or around the
 *       A-frame to the newly raised opposite Cell) and launch collected Pollen.</li>
 *   <li>Drive to the Loading Zone edge without touching the perimeter wall to earn BOTH
 *       LEAVE (+3 pts) and AUTO PARK (+5 pts).</li>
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
    public static final double RED_FLOWER_X_IN = 3.54;
    public static final double RED_FLOWER_Y_IN = 48.0;
    public static final double FLOWER_OUTER_RADIUS_IN = 2.75;

    // ---- Tunable Launch & Timing Constants ----
    /**
     * Set to 0.0 if the shooter launches out the front (intake side), or 180.0 if it launches
     * out the back.
     */
    public static double SHOOTER_HEADING_OFFSET_DEG = 0.0;

    /**
     * Y coordinate (inches from Audience wall on Red) to launch into the Audience Hive Cell
     * (Cell opening is at y = 53.4 in). Lower = farther shot, higher = closer shot.
     */
    public static double SHOOT_INITIAL_Y_IN = 22.0;

    /**
     * Y coordinate (inches from Audience wall on Red) to launch into the opposite Rear Hive Cell
     * (Cell opening is at y = 90.6 in) if Cycle 1 already tipped the Hive.
     */
    public static double SHOOT_OPPOSITE_Y_IN = 122.0;

    /** How long (seconds) to feed/shoot a full load of up to 4 Pollen once at launch pose. */
    public static double SHOOT_DURATION_SEC = 3.2;

    /** How long (seconds) to dwell at the Flower retrieval opening while intaking 4 Pollen. */
    public static double FLOWER_INTAKE_DWELL_SEC = 1.8;

    /** Extra dwell (seconds) at the end of a Garden sweep so the last Pollen enters the hopper. */
    public static double GARDEN_INTAKE_DWELL_SEC = 0.6;

    /** Max time (seconds) allowed for any single path segment before advancing safely. */
    public static double PATH_TIMEOUT_SEC = 6.0;

    /**
     * Match elapsed time (seconds) at which Auto aborts remaining scoring cycles and heads
     * straight to Leave + Auto Park (30 s Auto total).
     */
    public static double FORCE_PARK_TIME_SEC = 25.5;

    // ---- Strategy Toggles (can also be toggled in INIT via Gamepad 1 X / Y) ----
    private boolean intakeFromFlower = true;          // true = Flower (4 stacked), false = Garden sweep
    private boolean secondCycleOppositeCell = false;  // false = initial Cell, true = newly raised Cell

    private boolean lastGamepadX = false;
    private boolean lastGamepadY = false;

    private final boolean isBlue;

    private Follower follower;
    private BioBuzzMechanisms mechanisms;
    private PoseFactory poses;

    // ---- Key Poses ----
    private Pose startPose;
    private Pose shootInitialPose;
    private Pose shootOppositePose;
    private Pose flowerApproachPose;
    private Pose flowerIntakePose;
    private Pose gardenApproachPose;
    private Pose gardenSweepEndPose;
    private Pose parkPose;

    // ---- Paths ----
    private Path startToShoot1;
    private Path shoot1ToFlowerApproach;
    private Path flowerApproachToIntake;
    private Path flowerIntakeToBackout;
    private Path shoot1ToGardenApproach;
    private Path gardenSweep;
    private Path intakeToShoot2Initial;
    private Path intakeToShoot2Opposite;
    private Path shootInitialToPark;
    private Path shootOppositeToPark;

    // ---- State Machine ----
    private enum AutoState {
        DRIVE_TO_SHOOT_1,
        SHOOT_1,
        DRIVE_TO_INTAKE_APPROACH,
        DRIVE_TO_INTAKE,
        INTAKE_DWELL,
        BACKOUT_FROM_INTAKE,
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
        telemetry.addData("Status", "Initialized - Ready");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        // Allow pre-match strategy toggles on Gamepad 1 without re-deploying code
        if (gamepad1.x && !lastGamepadX) {
            intakeFromFlower = !intakeFromFlower;
            buildPaths();
        }
        lastGamepadX = gamepad1.x;

        if (gamepad1.y && !lastGamepadY) {
            secondCycleOppositeCell = !secondCycleOppositeCell;
        }
        lastGamepadY = gamepad1.y;

        follower.update();

        telemetry.addData("Alliance", isBlue ? "BLUE (180 deg rotated)" : "RED");
        telemetry.addData("Intake Source [G1 X]", intakeFromFlower ? "FLOWER (4 stacked)" : "GARDEN (wall sweep)");
        telemetry.addData("Cycle 2 Target [G1 Y]", secondCycleOppositeCell ? "OPPOSITE CELL (post-tip)" : "INITIAL CELL (ensure tip)");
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

        // Re-lock starting pose at START in case robot was nudged during init wait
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
                    enterState(AutoState.DRIVE_TO_INTAKE_APPROACH);
                }
                break;

            case DRIVE_TO_INTAKE_APPROACH:
                mechanisms.setState(BioBuzzMechanisms.State.IDLE);
                if (isPathDone()) {
                    enterState(AutoState.DRIVE_TO_INTAKE);
                }
                break;

            case DRIVE_TO_INTAKE:
                mechanisms.setState(BioBuzzMechanisms.State.INTAKE);
                if (isPathDone()) {
                    enterState(AutoState.INTAKE_DWELL);
                }
                break;

            case INTAKE_DWELL:
                mechanisms.setState(BioBuzzMechanisms.State.INTAKE);
                double dwell = intakeFromFlower ? FLOWER_INTAKE_DWELL_SEC : GARDEN_INTAKE_DWELL_SEC;
                if (stateTimer.seconds() >= dwell) {
                    if (intakeFromFlower) {
                        enterState(AutoState.BACKOUT_FROM_INTAKE);
                    } else {
                        enterState(AutoState.DRIVE_TO_SHOOT_2);
                    }
                }
                break;

            case BACKOUT_FROM_INTAKE:
                // Keep intake spinning briefly while backing clear of the Flower so final Pollen seats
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
        // 1. Start flush with back against Red perimeter wall (x = 0 -> center x = 8.5 in),
        //    y = 24.0 in (clear of Garden y=[0,2] and Red Flower y=48.0).
        startPose = poses.of(HALF_LENGTH_IN, 24.0, 0.0);

        // 2. Aligned launch pose facing straight into the initially raised Hive Cell
        //    (Red Audience Cell opening at x = 59.25, y = 53.4).
        shootInitialPose = poses.of(RED_HIVE_X_IN, SHOOT_INITIAL_Y_IN, 90.0 + SHOOTER_HEADING_OFFSET_DEG);

        // 3. Aligned launch pose facing straight into the opposite Hive Cell after Tip #1
        //    (Red Rear Cell opening at x = 59.25, y = 90.6).
        shootOppositePose = poses.of(RED_HIVE_X_IN, SHOOT_OPPOSITE_Y_IN, 270.0 + SHOOTER_HEADING_OFFSET_DEG);

        // 4. Red Flower intake poses (Flower axis at x = 3.54, y = 48.0; opening faces +X).
        //    With 17" length (half = 8.5"), front edge sits at x = center - 8.5 when facing 180 deg.
        //    At center x = 14.8, front 6.5" centered intake sits at x = 6.3 (right at Flower opening).
        double flowerIntakeCenterX = RED_FLOWER_X_IN + FLOWER_OUTER_RADIUS_IN + HALF_LENGTH_IN; // 14.79 in
        flowerApproachPose = poses.of(24.0, RED_FLOWER_Y_IN, 180.0);
        flowerIntakePose = poses.of(flowerIntakeCenterX, RED_FLOWER_Y_IN, 180.0);

        // 5. Optional Red Garden sweep poses (4 Pollen along y = 0..2, x = 0..23).
        //    Robot width = 10" (half = 5.0"), centered 6.5" intake spans y = center - 3.25 to +3.25.
        //    Sweeping at y = 5.5 keeps side 0.5" off wall while intake catches Garden balls.
        gardenApproachPose = poses.of(28.0, HALF_WIDTH_IN + 0.5, 180.0);
        gardenSweepEndPose = poses.of(HALF_LENGTH_IN + 2.0, HALF_WIDTH_IN + 0.5, 180.0);

        // 6. Leave (+3) + Auto Park (+5) pose:
        //    Red Loading Zone is x = [0, 11.0], y = [96.5, 119.5].
        //    At x = 17.0 facing 180 deg, robot spans x = [8.5, 25.5]: 2.5" inside Loading Zone
        //    AND 8.5" completely clear of the perimeter wall (x = 0)!
        parkPose = poses.of(17.0, 108.0, 180.0);
    }

    private void buildPaths() {
        // Start -> Cycle 1 Launch
        startToShoot1 = line(startPose, shootInitialPose)
                .linear(startPose, shootInitialPose);

        // Cycle 1 Launch -> Flower Approach -> Flower Intake -> Backout
        Pose flowerMidControl = poses.of(36.0, 32.0, 135.0);
        shoot1ToFlowerApproach = curve(shootInitialPose, flowerMidControl, flowerApproachPose)
                .linear(shootInitialPose, flowerApproachPose);
        flowerApproachToIntake = line(flowerApproachPose, flowerIntakePose)
                .constant(flowerIntakePose);
        flowerIntakeToBackout = line(flowerIntakePose, flowerApproachPose)
                .constant(flowerApproachPose);

        // Cycle 1 Launch -> Garden Approach -> Garden Sweep
        shoot1ToGardenApproach = line(shootInitialPose, gardenApproachPose)
                .linear(shootInitialPose, gardenApproachPose);
        gardenSweep = line(gardenApproachPose, gardenSweepEndPose)
                .constant(gardenSweepEndPose);

        // Intake -> Cycle 2 Launch (Initial Cell OR Opposite Cell around Red A-frame at x=47.3)
        Pose cycle2Start = intakeFromFlower ? flowerApproachPose : gardenSweepEndPose;
        intakeToShoot2Initial = curve(cycle2Start, poses.of(36.0, 26.0, 110.0), shootInitialPose)
                .linear(cycle2Start, shootInitialPose);
        intakeToShoot2Opposite = curve(
                cycle2Start,
                poses.of(28.0, 82.0, 225.0),   // Stay well left of Red A-frame leg (x = 47.3)
                poses.of(34.0, 118.0, 270.0),
                shootOppositePose
        ).linear(cycle2Start, shootOppositePose);

        // Cycle 2 Launch -> Leave + Auto Park (staying clear of A-frame at x=47.3, y=[51,93])
        shootInitialToPark = curve(
                shootInitialPose,
                poses.of(28.0, 44.0, 135.0),
                poses.of(28.0, 84.0, 180.0),
                parkPose
        ).linear(shootInitialPose, parkPose);

        shootOppositeToPark = line(shootOppositePose, parkPose)
                .linear(shootOppositePose, parkPose);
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

            case DRIVE_TO_INTAKE_APPROACH:
                follower.follow(intakeFromFlower ? shoot1ToFlowerApproach : shoot1ToGardenApproach);
                break;

            case DRIVE_TO_INTAKE:
                follower.follow(intakeFromFlower ? flowerApproachToIntake : gardenSweep);
                break;

            case INTAKE_DWELL:
                follower.hold(intakeFromFlower ? flowerIntakePose : gardenSweepEndPose);
                break;

            case BACKOUT_FROM_INTAKE:
                follower.follow(flowerIntakeToBackout);
                break;

            case DRIVE_TO_SHOOT_2:
                follower.follow(secondCycleOppositeCell ? intakeToShoot2Opposite : intakeToShoot2Initial);
                break;

            case SHOOT_2:
                follower.hold(secondCycleOppositeCell ? shootOppositePose : shootInitialPose);
                break;

            case DRIVE_TO_PARK:
                // Use the prebuilt path from whichever launch pose we are at, or a safe corridor
                // curve if triggered mid-routine by FORCE_PARK_TIME_SEC.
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
