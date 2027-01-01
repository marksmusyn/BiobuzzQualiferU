package org.firstinspires.ftc.teamcode.auto;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

/**
 * Non-blocking intake and PIDF-controlled flywheel launcher subsystem matching
 * BioBuzzStarterbotTeleopMecanum.java.
 *
 * <p>Hardware names:
 * <ul>
 *   <li>DcMotor: {@code intake} (1 motor, centered 6.5" intake on the 10" front face)</li>
 *   <li>DcMotorEx: {@code launcher} (1 motor, RUN_USING_ENCODER velocity PIDF)</li>
 *   <li>CRServos: {@code leftIntakeServo}, {@code rightIntakeServo},
 *       {@code windmillServo}, {@code windmillServo2}</li>
 * </ul>
 */
public class BioBuzzMechanisms {

    // Launcher velocity PIDF & setpoints (ticks/sec), matching BioBuzzStarterbotTeleopMecanum
    public static double LAUNCHER_TARGET_VELOCITY = 1250.0;
    public static double LAUNCHER_MIN_VELOCITY = 1200.0;
    public static double LAUNCHER_P = 40.0;
    public static double LAUNCHER_I = 0.0;
    public static double LAUNCHER_D = 0.0;
    public static double LAUNCHER_F = 12.5;

    public static double INTAKE_POWER = 1.0;
    public static double SHOOT_AGITATE_INTAKE_POWER = 0.5;
    public static double FEEDER_POWER = 1.0;

    public enum State {
        IDLE,
        INTAKE,
        INTAKE_AND_PRESPIN,
        PRESPIN,
        SHOOT,
        OUTTAKE
    }

    private final DcMotor intake;
    private final DcMotorEx launcher;
    private final CRServo leftIntakeServo;
    private final CRServo rightIntakeServo;
    private final CRServo windmillServo;
    private final CRServo windmillServo2;

    private State state = State.IDLE;
    private double targetVelocity = LAUNCHER_TARGET_VELOCITY;

    public BioBuzzMechanisms(HardwareMap hardwareMap) {
        intake = hardwareMap.get(DcMotor.class, "intake");
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        windmillServo = hardwareMap.get(CRServo.class, "windmillServo");
        windmillServo2 = hardwareMap.get(CRServo.class, "windmillServo2");
        leftIntakeServo = hardwareMap.get(CRServo.class, "leftIntakeServo");
        rightIntakeServo = hardwareMap.get(CRServo.class, "rightIntakeServo");

        // Directions matching BioBuzzStarterbotTeleopMecanum
        intake.setDirection(DcMotor.Direction.REVERSE);
        intake.setZeroPowerBehavior(BRAKE);

        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        launcher.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(LAUNCHER_P, LAUNCHER_I, LAUNCHER_D, LAUNCHER_F)
        );

        leftIntakeServo.setDirection(DcMotorSimple.Direction.REVERSE);
        rightIntakeServo.setDirection(DcMotorSimple.Direction.FORWARD);
        windmillServo.setDirection(DcMotorSimple.Direction.FORWARD);
        windmillServo2.setDirection(DcMotorSimple.Direction.REVERSE);

        stopAll();
    }

    public void setState(State newState) {
        this.state = newState;
    }

    public void setTargetVelocity(double ticksPerSecond) {
        this.targetVelocity = ticksPerSecond;
    }

    public State getState() {
        return state;
    }

    public double getLauncherVelocity() {
        return launcher.getVelocity();
    }

    public boolean isLauncherAtSpeed() {
        return launcher.getVelocity() >= LAUNCHER_MIN_VELOCITY;
    }

    /**
     * Call once per OpMode loop() to apply motor velocity PIDF and feeder servo powers.
     */
    public void update() {
        double intakePower = 0.0;
        double feederPower = 0.0;
        double launcherVel = 0.0;

        switch (state) {
            case IDLE:
                break;

            case INTAKE:
                intakePower = INTAKE_POWER;
                break;

            case INTAKE_AND_PRESPIN:
                intakePower = INTAKE_POWER;
                launcherVel = targetVelocity;
                break;

            case PRESPIN:
                launcherVel = targetVelocity;
                break;

            case SHOOT:
                launcherVel = targetVelocity;
                if (isLauncherAtSpeed()) {
                    feederPower = FEEDER_POWER;
                    intakePower = SHOOT_AGITATE_INTAKE_POWER;
                }
                break;

            case OUTTAKE:
                intakePower = -0.75;
                break;
        }

        launcher.setVelocity(launcherVel);
        intake.setPower(intakePower);
        leftIntakeServo.setPower(intakePower);
        rightIntakeServo.setPower(intakePower);
        windmillServo.setPower(feederPower);
        windmillServo2.setPower(feederPower);
    }

    public void stopAll() {
        state = State.IDLE;
        launcher.setVelocity(0);
        intake.setPower(0);
        leftIntakeServo.setPower(0);
        rightIntakeServo.setPower(0);
        windmillServo.setPower(0);
        windmillServo2.setPower(0);
    }
}
