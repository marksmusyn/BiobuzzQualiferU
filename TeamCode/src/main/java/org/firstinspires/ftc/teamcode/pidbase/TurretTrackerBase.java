package org.firstinspires.ftc.teamcode.pidbase;

import android.graphics.Canvas;
import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;
import org.firstinspires.ftc.vision.opencv.ColorRange;
import org.opencv.core.Mat;
import org.opencv.imgproc.Imgproc;

import java.util.List;
import java.util.Locale;
import java.util.concurrent.TimeUnit;

/**
 * Shared turret tracker + drivetrain.
 *
 * GRAY version (TurretTrackerRed / Blue): boosts image contrast before tag detection. X toggles it.
 * COLOR version (TurretTrackerColorRed / ColorBlue): when no tag is visible, turns toward
 * a red or blue patch (the hive) until the tag comes into view. The tag always wins.
 *
 * Y turns the turret on or off. It starts OFF.
 * Assumes the webcam is mounted upright ON the turret, so it rotates with it.
 */
public abstract class TurretTrackerBase extends LinearOpMode {

    // ---- Turret ----
    private static final double TICKS_PER_DEGREE = 4.27;   // (Ticks_Per_Rev * Gear_Ratio) / 360.0
    private static final double TRACKING_DIRECTION = 1.0;  // Flip to -1.0 if it turns away
    private static final int MIN_TURRET_TICKS = -1200;
    private static final int MAX_TURRET_TICKS = 1200;      // Keep short of any cable or hard stop
    private static final double MAX_TRACKING_POWER = 0.40;
    private static final double MAX_SWEEP_POWER = 0.25;
    private static final int SWEEP_TARGET_TICKS = MAX_TURRET_TICKS; // Sweeps one way only
    private static final double HOLD_AFTER_LOSS_SEC = 3.0; // Wait where the tag was before sweeping

    // ---- PD + kS ----
    private static final double KP = 0.012;
    private static final double KD = 0.0003;
    private static final double KS = 0.02;
    private static final double ANGLE_DEADBAND_DEG = 1.5;
    private static final int DEADBAND_TICKS =
            (int) Math.round(ANGLE_DEADBAND_DEG * TICKS_PER_DEGREE);

    // ---- Safety ----
    private static final double FAULT_MIN_POWER = 0.15;    // Must stay below both power caps
    private static final double WRONG_WAY_TICKS_PER_SEC = 100;
    private static final double WRONG_WAY_LIMIT_SEC = 0.5;
    private static final double STALL_TICKS_PER_SEC = 20;
    private static final double STALL_LIMIT_SEC = 1.0;

    // ---- Vision ----
    private static final int TARGET_TAG_ID = -1;           // Single tags only. -1 = any
    private static final float DECIMATION = 3;             // 2 = sees farther, 3 = reacts faster
    private static final int EXPOSURE_MS = 6;
    private static final int GAIN = 250;
    private static final int IMAGE_WIDTH = 640;
    private static final int IMAGE_HEIGHT = 480;

    // ---- Color assist ----
    private static final double HORIZONTAL_FOV_DEG = 55;   // Approximate webcam field of view
    private static final double MIN_BLOB_AREA = 800;       // Raise if it chases small red/blue objects
    private static final double MAX_BLOB_AREA = 80000;
    private static final long COLOR_MEMORY_NS = 500_000_000L;

    // ---- Latency compensation ----
    private static final int HISTORY_SIZE = 512;
    private static final long MAX_FRAME_AGE_NS = 500_000_000L;
    private final long[] historyTimeNs = new long[HISTORY_SIZE];
    private final int[] historyTicks = new int[HISTORY_SIZE];
    private int historyNext = 0;
    private int historyCount = 0;

    private final boolean redAlliance;
    private final boolean useColor;

    private DcMotorEx turretMotor;
    private AprilTagProcessor aprilTag;
    private ColorBlobLocatorProcessor colorLocator;
    private VisionPortal visionPortal;

    private volatile boolean boostContrast = true;
    private volatile long colorFrameTimeNs = 0;

    /** Gray version. */
    protected TurretTrackerBase(boolean redAlliance) {
        this(redAlliance, false);
    }

    protected TurretTrackerBase(boolean redAlliance, boolean useColor) {
        this.redAlliance = redAlliance;
        this.useColor = useColor;
    }

    @Override
    public void runOpMode() {
        initTurret();
        Drivetrain drivetrain = new Drivetrain(hardwareMap);
        boolean cameraReady = initVision();

        while (opModeInInit()) {
            telemetry.addData("Alliance", redAlliance ? "RED" : "BLUE");
            telemetry.addData("Version", useColor ? "COLOR assist" : "GRAY");
            telemetry.addLine("Press Y after Start to turn the turret on.");
            telemetry.addLine("Start with turret centered.");
            if (!cameraReady) telemetry.addLine("WARNING: camera not streaming");
            telemetry.update();
            sleep(20);
        }

        ElapsedTime wrongWayTimer = new ElapsedTime();
        ElapsedTime stallTimer = new ElapsedTime();
        ElapsedTime lostTimer = new ElapsedTime();
        boolean faulted = false;
        boolean turretOn = false;
        boolean yWasDown = false;
        boolean xWasDown = false;
        double power = 0;
        int targetTicks = 0;
        double latencyMs = -1;
        AprilTagDetection target = null;

        long lastColorFrameNs = 0;
        long colorSeenNs = 0;
        int colorTicks = 0;

        while (opModeIsActive()) {
            drivetrain.drive(gamepad1);

            boolean yDown = gamepad1.y;
            if (yDown && !yWasDown) turretOn = !turretOn;
            yWasDown = yDown;

            boolean xDown = gamepad1.x;
            if (xDown && !xWasDown) boostContrast = !boostContrast;
            xWasDown = xDown;

            int currentTicks = turretMotor.getCurrentPosition();
            recordPosition(System.nanoTime(), currentTicks);

            // null means no new camera frame since the last call
            List<AprilTagDetection> fresh = aprilTag.getFreshDetections();
            if (fresh != null) {
                AprilTagDetection seen = selectTarget(fresh);
                if (seen != null) {
                    target = seen;
                    lostTimer.reset();

                    long ageNs = System.nanoTime() - seen.frameAcquisitionNanoTime;
                    boolean timestampOk = ageNs >= 0 && ageNs <= MAX_FRAME_AGE_NS;
                    latencyMs = timestampOk ? ageNs / 1e6 : -1;

                    int ticksAtFrame = timestampOk
                            ? positionAt(seen.frameAcquisitionNanoTime)
                            : currentTicks;
                    targetTicks = aimTicks(ticksAtFrame, seen.ftcPose.bearing);
                }
            }
            if (target != null && lostTimer.seconds() > 0.5) target = null;

            // Color assist: use each camera frame only once
            if (useColor) {
                long frameNs = colorFrameTimeNs;
                if (frameNs != lastColorFrameNs) {
                    lastColorFrameNs = frameNs;
                    List<ColorBlobLocatorProcessor.Blob> blobs = colorLocator.getBlobs();
                    ColorBlobLocatorProcessor.Util.filterByCriteria(
                            ColorBlobLocatorProcessor.BlobCriteria.BY_CONTOUR_AREA,
                            MIN_BLOB_AREA, MAX_BLOB_AREA, blobs);
                    if (!blobs.isEmpty()) {
                        // Largest blob first. Positive bearing = left of center.
                        double x = blobs.get(0).getBoxFit().center.x;
                        double bearing = (IMAGE_WIDTH / 2.0 - x) / IMAGE_WIDTH * HORIZONTAL_FOV_DEG;
                        colorTicks = aimTicks(positionAt(frameNs), bearing);
                        colorSeenNs = System.nanoTime();
                    }
                }
            }
            boolean colorVisible = useColor && colorSeenNs != 0
                    && System.nanoTime() - colorSeenNs < COLOR_MEMORY_NS;

            String state = "tracking tag";
            if (!turretOn) {
                target = null;
                targetTicks = currentTicks;
                state = "off";
            } else if (target == null) {
                if (lostTimer.seconds() <= HOLD_AFTER_LOSS_SEC) {
                    state = "holding"; // targetTicks keeps the last known position
                } else if (colorVisible) {
                    targetTicks = colorTicks;
                    state = "following color";
                } else {
                    targetTicks = SWEEP_TARGET_TICKS;
                    state = "sweeping";
                }
            }

            double velocity = turretMotor.getVelocity(); // ticks per second
            boolean pushing = Math.abs(power) > FAULT_MIN_POWER;
            if (!(pushing && power * velocity < 0 && Math.abs(velocity) > WRONG_WAY_TICKS_PER_SEC)) {
                wrongWayTimer.reset();
            }
            if (!(pushing && Math.abs(velocity) < STALL_TICKS_PER_SEC)) {
                stallTimer.reset();
            }
            if (wrongWayTimer.seconds() > WRONG_WAY_LIMIT_SEC
                    || stallTimer.seconds() > STALL_LIMIT_SEC) {
                faulted = true;
            }

            double maxPower = (target == null) ? MAX_SWEEP_POWER : MAX_TRACKING_POWER;
            power = (faulted || !turretOn)
                    ? 0 : turretPower(targetTicks, currentTicks, velocity, maxPower);
            turretMotor.setPower(power);

            if (faulted) telemetry.addLine("STOPPED: turret stalled or moved against power.");
            telemetry.addData("Turret (Y)", state);
            if (!useColor) telemetry.addData("Contrast boost (X)", boostContrast ? "ON" : "OFF");
            if (useColor) telemetry.addData("Color patch", colorVisible ? "seen" : "none");
            telemetry.addData("Alliance", redAlliance ? "RED" : "BLUE");
            telemetry.addData("Target", target == null ? "none" : describe(target));
            if (target != null) {
                telemetry.addData("Bearing (deg)", "%.1f", target.ftcPose.bearing);
                telemetry.addData("Vision latency (ms)", "%.0f", latencyMs);
            }
            telemetry.addData("Power", "%.2f", power);
            telemetry.addData("Ticks (Cur / Tgt)", "%d / %d", currentTicks, targetTicks);
            for (AprilTagDetection d : aprilTag.getDetections()) {
                telemetry.addData("Sees", "%s | pose=%b | wanted=%b",
                        describe(d), d.ftcPose != null, isWanted(d));
            }
            telemetry.update();
        }

        visionPortal.close();
    }

    private void initTurret() {
        turretMotor = hardwareMap.get(DcMotorEx.class, "turretMotor");
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // Encoder is still readable
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    /** Turret position that points at the given bearing, inside the limits. */
    private int aimTicks(int ticksAtFrame, double bearingDeg) {
        int offset = (int) Math.round(bearingDeg * TICKS_PER_DEGREE * TRACKING_DIRECTION);
        return Range.clip(ticksAtFrame + offset, MIN_TURRET_TICKS, MAX_TURRET_TICKS);
    }

    private double turretPower(int targetTicks, int currentTicks, double velocity, double maxPower) {
        int error = targetTicks - currentTicks;
        if (Math.abs(error) <= DEADBAND_TICKS) return 0;

        double power = KP * error - KD * velocity + KS * Math.signum(error);
        power = Range.clip(power, -maxPower, maxPower);

        // Never push further past a limit
        if (currentTicks >= MAX_TURRET_TICKS && power > 0) return 0;
        if (currentTicks <= MIN_TURRET_TICKS && power < 0) return 0;
        return power;
    }

    private boolean initVision() {
        aprilTag = new AprilTagProcessor.Builder().build();
        aprilTag.setDecimation(DECIMATION);

        VisionPortal.Builder builder = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .setCameraResolution(new Size(IMAGE_WIDTH, IMAGE_HEIGHT))
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG);

        // Processors run in the order they are added
        if (useColor) {
            colorLocator = new ColorBlobLocatorProcessor.Builder()
                    .setTargetColorRange(redAlliance ? ColorRange.RED : ColorRange.BLUE)
                    .setContourMode(ColorBlobLocatorProcessor.ContourMode.EXTERNAL_ONLY)
                    .setDrawContours(true)
                    .setBlurSize(5)
                    .build();
            builder.addProcessor(aprilTag);
            builder.addProcessor(colorLocator);
            builder.addProcessor(new FrameStamp());
        } else {
            builder.addProcessor(new GrayBoost()); // Before aprilTag, so it sees the result
            builder.addProcessor(aprilTag);
        }
        visionPortal = builder.build();

        return setManualExposure();
    }

    /** Turns the frame grayscale and spreads out its contrast. */
    private class GrayBoost implements VisionProcessor {
        private final Mat gray = new Mat();

        @Override
        public void init(int width, int height, CameraCalibration calibration) {
        }

        @Override
        public Object processFrame(Mat frame, long captureTimeNanos) {
            if (boostContrast) {
                Imgproc.cvtColor(frame, gray, Imgproc.COLOR_RGB2GRAY);
                Imgproc.equalizeHist(gray, gray);
                Imgproc.cvtColor(gray, frame, frame.channels() == 4
                        ? Imgproc.COLOR_GRAY2RGBA : Imgproc.COLOR_GRAY2RGB);
            }
            return null;
        }

        @Override
        public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight,
                                float scaleBmpPxToCanvasPx, float scaleCanvasDensity,
                                Object userContext) {
        }
    }

    /** Records when the latest color-processed frame was captured. */
    private class FrameStamp implements VisionProcessor {
        @Override
        public void init(int width, int height, CameraCalibration calibration) {
        }

        @Override
        public Object processFrame(Mat frame, long captureTimeNanos) {
            colorFrameTimeNs = captureTimeNanos;
            return null;
        }

        @Override
        public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight,
                                float scaleBmpPxToCanvasPx, float scaleCanvasDensity,
                                Object userContext) {
        }
    }

    /** Of the valid detections, returns the one nearest the image center. */
    private AprilTagDetection selectTarget(List<AprilTagDetection> detections) {
        AprilTagDetection best = null;
        for (AprilTagDetection detection : detections) {
            if (!isWanted(detection)) continue;
            if (best == null
                    || Math.abs(detection.ftcPose.bearing) < Math.abs(best.ftcPose.bearing)) {
                best = detection;
            }
        }
        return best;
    }

    private boolean isWanted(AprilTagDetection detection) {
        if (detection.ftcPose == null) return false;

        if (detection instanceof AprilTagClusterDetection) {
            AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
            if (cluster.metadata == null || cluster.metadata.name == null) return false;
            String name = cluster.metadata.name.toUpperCase(Locale.US);
            // Our alliance only, and right-side up (a scorable cell)
            return name.startsWith(redAlliance ? "R" : "B")
                    && Math.abs(detection.ftcPose.roll) < 90;
        }

        if (detection instanceof AprilTagSingleDetection) {
            return TARGET_TAG_ID < 0
                    || ((AprilTagSingleDetection) detection).id == TARGET_TAG_ID;
        }
        return false;
    }

    private String describe(AprilTagDetection detection) {
        if (detection instanceof AprilTagClusterDetection) {
            AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
            return cluster.metadata != null ? cluster.metadata.name : "Unknown Cluster";
        }
        return "Tag " + ((AprilTagSingleDetection) detection).id;
    }

    private void recordPosition(long timeNs, int ticks) {
        historyTimeNs[historyNext] = timeNs;
        historyTicks[historyNext] = ticks;
        historyNext = (historyNext + 1) % HISTORY_SIZE;
        if (historyCount < HISTORY_SIZE) historyCount++;
    }

    /** Turret position at the given time (or the oldest one still stored). */
    private int positionAt(long timeNs) {
        int index = historyNext;
        int result = 0;
        for (int i = 0; i < historyCount; i++) {
            index = (index - 1 + HISTORY_SIZE) % HISTORY_SIZE;
            result = historyTicks[index];
            if (historyTimeNs[index] <= timeNs) {
                return result;
            }
        }
        return result;
    }

    private boolean setManualExposure() {
        // Give up after 5 s so a dead camera cannot block init and driving
        ElapsedTime wait = new ElapsedTime();
        while (!isStopRequested() && wait.seconds() < 5
                && visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) {
            sleep(20);
        }
        if (isStopRequested()
                || visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) return false;

        ExposureControl exposureControl = visionPortal.getCameraControl(ExposureControl.class);
        if (exposureControl != null) {
            if (exposureControl.getMode() != ExposureControl.Mode.Manual) {
                exposureControl.setMode(ExposureControl.Mode.Manual);
                sleep(50);
            }
            exposureControl.setExposure(EXPOSURE_MS, TimeUnit.MILLISECONDS);
            sleep(20);
        }

        GainControl gainControl = visionPortal.getCameraControl(GainControl.class);
        if (gainControl != null) {
            gainControl.setGain(GAIN);
            sleep(20);
        }
        return true;
    }
}