package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;


@TeleOp(name = "18841 TeleOp - BioBuzz", group = "BioBuzz")
public class RobotCodeKayden extends LinearOpMode {
    public static double nServo_PositionA = 0.0;
    public static double nServo_PositionB = 0.3;
    public static double pServo_PositionA = 1.0;
    public static double pServo_PositionB = 0.7;

    private boolean toggleda = false; // nServo toggle
    private boolean toggledb = false; // pServo toggle
    private boolean aWasPressed = false;
    private boolean yWasPressed = false;


    @Override
    public void runOpMode() {
        // 1. Initialize Hardware Variables from the HardwareMap
        Servo nServo = hardwareMap.get(Servo.class, "nServo");
        Servo pServo = hardwareMap.get(Servo.class, "pServo");

        DcMotor leftFrontDrive = hardwareMap.get(DcMotor.class, "lfd");
        DcMotor rightFrontDrive = hardwareMap.get(DcMotor.class, "rfd");
        DcMotor leftBackDrive = hardwareMap.get(DcMotor.class, "lbd");
        DcMotor rightBackDrive = hardwareMap.get(DcMotor.class, "rbd");

        DcMotorEx intake = hardwareMap.get(DcMotorEx.class, "Intake");
        DcMotorEx shooterPollen = hardwareMap.get(DcMotorEx.class, "Pollen");
        DcMotorEx shooterNectar = hardwareMap.get(DcMotorEx.class, "Nectar");

        // Initialize IMU for Field-Centric Drive
        IMU imu = hardwareMap.get(IMU.class, "imu");
        RevHubOrientationOnRobot.LogoFacingDirection logoDirection =
                RevHubOrientationOnRobot.LogoFacingDirection.UP;
        RevHubOrientationOnRobot.UsbFacingDirection usbDirection =
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;

        RevHubOrientationOnRobot orientationOnRobot = new
                RevHubOrientationOnRobot(logoDirection, usbDirection);
        imu.initialize(new IMU.Parameters(orientationOnRobot));

        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterNectar.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterPollen.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // 2. Set Motor Directions
        leftFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        rightFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightBackDrive.setDirection(DcMotor.Direction.REVERSE);
        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        shooterNectar.setDirection(DcMotorSimple.Direction.FORWARD);
        shooterPollen.setDirection(DcMotorSimple.Direction.FORWARD);

        // 3. Set Zero Power Behavior to BRAKE
        leftFrontDrive.setZeroPowerBehavior(BRAKE);
        rightFrontDrive.setZeroPowerBehavior(BRAKE);
        leftBackDrive.setZeroPowerBehavior(BRAKE);
        rightBackDrive.setZeroPowerBehavior(BRAKE);
        intake.setZeroPowerBehavior(BRAKE);
        shooterPollen.setZeroPowerBehavior(BRAKE);
        shooterNectar.setZeroPowerBehavior(BRAKE);

        // 4. Setup TPS calculations
        double iMaxRPM = 1150.0;
        double iTPR = 537.7;
        double iMaxTPS = (iMaxRPM / 60.0) * iTPR;

        double pollenTargetTPS = 1000.0;
        double nectarTargetTPS = 2000.0;

        boolean pollenOn = false;
        boolean lastLBState = false;

        boolean nectarOn = false;
        boolean lastRBState = false;

        boolean lastG2Up = false;
        boolean lastG2Down = false;
        boolean lastG2Right = false;
        boolean lastG2Left = false;

        telemetry.addData("Status", "Initialized. Waiting for Start.");
        telemetry.update();

        // 5. Wait for START
        waitForStart();
        
        while (opModeIsActive()) {

            // Gamepad 1: Field-Centric Drive Controls
            double forward = -gamepad1.left_stick_y;
            double strafe  = gamepad1.left_stick_x;
            double rotate  = gamepad1.right_stick_x;

            // Reset Field-Centric Yaw Heading (G1 Start)
            if (gamepad1.start) {
                imu.resetYaw();
            }

            double botHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

            // Rotate movement vector by robot heading for Field-Centric drive
            double rotX = strafe * Math.cos(-botHeading) - forward * Math.sin(-botHeading);
            double rotY = strafe * Math.sin(-botHeading) + forward * Math.cos(-botHeading);

            // MECANUM DRIVE CALCULATIONS (FIELD CENTRIC)
            double leftFrontPower  = rotY + rotX + rotate;
            double rightFrontPower = rotY - rotX - rotate;
            double leftBackPower   = rotY - rotX + rotate;
            double rightBackPower  = rotY + rotX - rotate;

            // Power Scaling
            double max = Math.max(Math.abs(leftFrontPower), Math.abs(rightFrontPower));
            max = Math.max(max, Math.abs(leftBackPower));
            max = Math.max(max, Math.abs(rightBackPower));

            if (max > 1.0) {
                leftFrontPower /= max;
                rightFrontPower /= max;
                leftBackPower /= max;
                rightBackPower /= max;
            }

            // Drive Speed Scaling (Default 60%, LT slows down to 20%, RT speeds up to 100%)
            double driveScale = 0.6 + (0.4 * gamepad1.right_trigger) - (0.4 * gamepad1.left_trigger);
            driveScale = Math.min(1.0, Math.max(0.15, driveScale));

            // Drivetrain Power
            leftFrontDrive.setPower(leftFrontPower * driveScale);
            rightFrontDrive.setPower(rightFrontPower * driveScale);
            leftBackDrive.setPower(leftBackPower * driveScale);
            rightBackDrive.setPower(rightBackPower * driveScale);

            // Gamepad 1: INTAKE (DPad Up = Forward, DPad Down = Reverse)
            double itargetTPS = 0;
            if (gamepad1.dpad_up) {
                itargetTPS = iMaxTPS;
            } else if (gamepad1.dpad_down) {
                itargetTPS = -0.75 * iMaxTPS;
            }
            intake.setVelocity(itargetTPS);

            // Gamepad 1: SERVOS (A = NServo, Y = PServo)
            if (gamepad1.a && !aWasPressed) {
                toggleda = !toggleda;
            }
            aWasPressed = gamepad1.a;

            if (gamepad1.y && !yWasPressed) {
                toggledb = !toggledb;
            }
            yWasPressed = gamepad1.y;

            nServo.setPosition(toggleda ? nServo_PositionA : nServo_PositionB);
            pServo.setPosition(toggledb ? pServo_PositionA : pServo_PositionB);

            // Gamepad 2: SHOOTER POWER ADJUSTMENTS
            // Pollen Target TPS (+100 with DPad Up, -100 with DPad Down)
            boolean g2Up = gamepad2.dpad_up;
            if (g2Up && !lastG2Up) {
                pollenTargetTPS += 100.0;
            }
            lastG2Up = g2Up;

            boolean g2Down = gamepad2.dpad_down;
            if (g2Down && !lastG2Down) {
                pollenTargetTPS = Math.max(0.0, pollenTargetTPS - 100.0);
            }
            lastG2Down = g2Down;

            // Nectar Target TPS (+100 with DPad Right, -100 with DPad Left)
            boolean g2Right = gamepad2.dpad_right;
            if (g2Right && !lastG2Right) {
                nectarTargetTPS += 100.0;
            }
            lastG2Right = g2Right;

            boolean g2Left = gamepad2.dpad_left;
            if (g2Left && !lastG2Left) {
                nectarTargetTPS = Math.max(0.0, nectarTargetTPS - 100.0);
            }
            lastG2Left = g2Left;

            // Gamepad 2: SHOOTERS (Shared Shaft Safety Logic)
            boolean shaftIsStopped = Math.abs(shooterPollen.getVelocity()) < 50.0 
                                  && Math.abs(shooterNectar.getVelocity()) < 50.0;

            // POLLEN SHOOTER TOGGLE (Gamepad 2 Left Bumper - LB)
            boolean currentLBState = gamepad2.left_bumper;
            if (currentLBState && !lastLBState) {
                if (pollenOn) {
                    pollenOn = false; // Always allow turning OFF
                } else if (!nectarOn && shaftIsStopped) {
                    pollenOn = true;
                }
            }
            lastLBState = currentLBState;

            double pTargetTPS = pollenOn ? pollenTargetTPS : 0;
            shooterPollen.setVelocity(pTargetTPS);

            // NECTAR SHOOTER TOGGLE (Gamepad 2 Right Bumper - RB)
            boolean currentRBState = gamepad2.right_bumper;
            if (currentRBState && !lastRBState) {
                if (nectarOn) {
                    nectarOn = false; // Always allow turning OFF
                } else if (!pollenOn && shaftIsStopped) {
                    nectarOn = true;
                }
            }
            lastRBState = currentRBState;

            double nTargetTPS = nectarOn ? nectarTargetTPS : 0;
            shooterNectar.setVelocity(nTargetTPS);

            // TELEMETRY
            telemetry.addData("Heading (Deg)", Math.toDegrees(botHeading));
            telemetry.addData("Drive Speed Scale", "%.0f%%", driveScale * 100);
            telemetry.addData("Drivetrain Power", "LF (%.2f), RF (%.2f), LB (%.2f), RB (%.2f)",
                    leftFrontPower, rightFrontPower, leftBackPower, rightBackPower);
            telemetry.addData("Intake Target TPS", itargetTPS);
            telemetry.addData("Intake Actual TPS", intake.getVelocity());
            telemetry.addData("Shooter Status", pollenOn ? "Pollen ACTIVE (G2 LB)" : (nectarOn ? "Nectar ACTIVE (G2 RB)" : (shaftIsStopped ? "STOPPED" : "Spinning Down...")));
            telemetry.addData("Pollen Target TPS (G2 DPad Up/Dn)", "%.0f TPS", pollenTargetTPS);
            telemetry.addData("Pollen Actual TPS", "%.0f TPS", shooterPollen.getVelocity());
            telemetry.addData("Nectar Target TPS (G2 DPad R/L)", "%.0f TPS", nectarTargetTPS);
            telemetry.addData("Nectar Actual TPS", "%.0f TPS", shooterNectar.getVelocity());
            telemetry.update();
        }
    }
}