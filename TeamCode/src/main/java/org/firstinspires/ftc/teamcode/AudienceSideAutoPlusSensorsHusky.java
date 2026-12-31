package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.hardware.dfrobot.HuskyLens; 

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

@Autonomous(name = "AudienceSide +Husky")
@Configurable
public class AudienceSideAutoPlusSensorsHusky extends LinearOpMode {

    /*
    Confirgurables for Panels
     */
    public static int turnIncrement = -1; // Rotation for parking
    public static long launchDuration = 6; // Hard-coded launch time in WHOLE SECONDS (6 is pretty good)
    public static double crawlPower = -0.25;
    public static int crawlTime = 7;
    public static int targetColorId = 1; // HuskyLens color ID for pollen (1 = Yellow)


    private DcMotor leftFrontDrive = null;
    private DcMotor leftBackDrive = null;
    private DcMotor rightFrontDrive = null;
    private DcMotor rightBackDrive = null;
    private DcMotorEx launcher = null;
    private DcMotor intake = null;
    private CRServo leftIntakeServo = null;
    private CRServo rightIntakeServo = null;
    private CRServo windmillServo = null;
    private Servo rgbLight;
    private VoltageSensor controlHubVoltageSensor;
    private IMU imu;
    private DistanceSensor hopperDistance; // REV 2m distance sensor in the hopper to detect pollen
    private AnalogInput rearDistance; // Swyft ranger LIDAR sensor at back of robot to detect field wall
    //private NormalizedColorSensor tapeColorSensor =
    private ColorSensor tapeColorSensor; // REV color sensor pointed at the field mats to detect color tape for parking
    //private AnalogInput floodgateSensor; // goBILDA power switch can report current draw
    private HuskyLens huskyLens; // DFRobot vision sensor

    double leftFrontPower;
    double rightFrontPower;
    double leftBackPower;
    double rightBackPower;
    public final int LAUNCHER_TARGET_VELOCITY = 1120; //May need to be updated
    double intakePower;
    static final double LED_RED    = 0.279;
    //static final double LED_YELLOW = 0.388;
    static final double LED_GREEN  = 0.500;

    // Swyft Ranger sensor: Default 20-degree mode range constants (in inches)
    private static final double MIN_VOLTAGE = 0.1;
    private static final double MAX_VOLTAGE = 3.2;
    private static final double MIN_INCHES = 2.0;
    private static final double MAX_INCHES = 60.0; // Change to 40.0 for 15° mode or 120.0 for 27° mode


    @Override
    public void runOpMode() {

        OpenLoopBackend bot =
                new OpenLoopBackend(
                        this,
                        OpenLoopBackend.DriveType.MECANUM
                );

        /*
         * Initialize the hardware variables. Note that the strings used here as parameters
         * to 'get' must correspond to the names assigned during the robot configuration
         * step.
         */
        leftFrontDrive = hardwareMap.get(DcMotor.class, "leftFrontDrive");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "rightFrontDrive");
        leftBackDrive = hardwareMap.get(DcMotor.class, "leftBackDrive");
        rightBackDrive = hardwareMap.get(DcMotor.class, "rightBackDrive");
        intake = hardwareMap.get(DcMotor.class, "intake");
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        windmillServo = hardwareMap.get(CRServo.class, "windmillServo");
        leftIntakeServo = hardwareMap.get(CRServo.class, "leftIntakeServo");
        rightIntakeServo = hardwareMap.get(CRServo.class, "rightIntakeServo");
        rgbLight = hardwareMap.get(Servo.class, "rgbShooterStatusLight");
        hopperDistance = hardwareMap.get(DistanceSensor.class, "hopperDistanceSensor");
        rearDistance = hardwareMap.get(AnalogInput.class, "backDistanceSensor");
        tapeColorSensor = hardwareMap.get(RevColorSensorV3.class, "revColorSensor");
        controlHubVoltageSensor = hardwareMap.get(VoltageSensor.class, "Control Hub");
        imu = hardwareMap.get(IMU.class, "imu");
        

        // Define how the CHub is physically mounted on the robot.
        // (Options: UP, DOWN, LEFT, RIGHT, FORWARD, BACKWARD)
        RevHubOrientationOnRobot orientationOnRobot = new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                RevHubOrientationOnRobot.UsbFacingDirection.UP
        );

        // Initialize the IMU with those mounting parameters
        imu.initialize(new IMU.Parameters(orientationOnRobot));

        // Retrieve the HuskyLens from the hardware map (configured as "huskylens" on I2C Port 1)
        huskyLens = hardwareMap.get(HuskyLens.class, "huskylens");

        // Switch the HuskyLens into Color Recognition mode
        huskyLens.selectAlgorithm(HuskyLens.Algorithm.COLOR_RECOGNITION);

         /*
         * Here we set our launcher to the RUN_USING_ENCODER runmode.
         * If you notice that you have no control over the velocity of the motor, it just jumps
         * right to a number much higher than your set point, make sure that your encoders are plugged
         * into the port right beside the motor itself. And that the motors polarity is consistent
         * through any wiring.
         */

        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(70, 0, 0, 12.8)); // tuned 12/28/26

        /*
         * set Feeders to an initial value to initialize the servo controller
         */
        leftIntakeServo.setPower(0);
        rightIntakeServo.setPower(0);
        windmillServo.setPower(0);

        /*
         * Much like our drivetrain motors, we set the right intake servo to reverse so that both
         * servos work to pull elements into the intake.
         */
        rightIntakeServo.setDirection(DcMotorSimple.Direction.REVERSE);
        windmillServo.setDirection(DcMotorSimple.Direction.FORWARD);

        intake.setDirection(DcMotorSimple.Direction.REVERSE); // Ryder saw a need to reverse the direction




        telemetry.addLine(
                "OpenLoop Mecanum Ready"
        );

        telemetry.addLine(
                "Waiting for start..."
        );

        telemetry.update();


        waitForStart();


        if (isStopRequested()) {
            return;
        }


        // =====================================================
        // YOUR AUTONOMOUS CODE GOES HERE
        // =====================================================

        /*
         * -----------------------------------------------------
         *             OPENLOOP AUTONOMOUS CODE
         * -----------------------------------------------------
         *
         * Add, remove, or rearrange the commands below.
         *
         * Do not edit anything outside this section.
         * -----------------------------------------------------
         */

        // Read the robot's orientation and extract the Yaw (Heading)
        YawPitchRollAngles orientation = imu.getRobotYawPitchRollAngles();
        double headingDegrees = orientation.getYaw(AngleUnit.DEGREES);


        // Read the Hopper distance in inches, hopefully detecting pollen
        double distanceInInches = hopperDistance.getDistance(DistanceUnit.INCH); // Format to 2 decimal places and send to the Driver Hub
        telemetry.addData("Hopper Distance (in)", "%.2f", distanceInInches);
        if (distanceInInches <=6) {
            telemetry.addLine("Hopper LOADED!");
        } else {
            telemetry.addLine("Hopper EMPTY?");
        }
        telemetry.addLine();

        /*
         * Rear distance sensor: Read the raw analog voltage
         * and display on the Driver Station via telemetry.
         */
        double voltage = rearDistance.getVoltage();

        // Convert distance sensor voltage to inches using linear interpolation
        double distanceInches = MIN_INCHES + ((voltage - MIN_VOLTAGE) / (MAX_VOLTAGE - MIN_VOLTAGE)) * (MAX_INCHES - MIN_INCHES);

        int redValue = tapeColorSensor.red();
        int blueValue = tapeColorSensor.blue();

        // SHOOT
        //launch(launchDuration);  // original time based shooting
        launch();

        // MOVE TOWARD PARKING ZONE
        bot.backward(12);
        bot.strafeRight(30);
        bot.backward(24*3);


        // TURN with IMU heading to point the robot's distance sensor to wall
        while (opModeIsActive() && headingDegrees < 90.0) {
            bot.turn(turnIncrement);
            headingDegrees = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
        }

        // CRAWL towards the wall using the distance sensor to stop
        voltage = rearDistance.getVoltage();
        distanceInches = MIN_INCHES + (((voltage - MIN_VOLTAGE) / (MAX_VOLTAGE - MIN_VOLTAGE)) * (MAX_INCHES - MIN_INCHES));
        while (opModeIsActive() && distanceInches > 5) {
            telemetry.addData("Rear Distance (in)", "%.2f", distanceInches);
            telemetry.update();

            voltage = rearDistance.getVoltage();
            distanceInches = MIN_INCHES + ((voltage - MIN_VOLTAGE) / (MAX_VOLTAGE - MIN_VOLTAGE)) * (MAX_INCHES - MIN_INCHES);

            /*
             * Send OpenLoop commands to travel to wall
             * (it seems like 6 or less inches as
             * input is too little to make it move at all

            bot.backward(7);
            bot.forward(3);
             */


            /*
             * Send incremental power to wheels
             */
            leftFrontDrive.setPower(crawlPower);
            rightFrontDrive.setPower(crawlPower);
            leftBackDrive.setPower(crawlPower);
            rightBackDrive.setPower(crawlPower);



        }

        // CRAWL towards the red/blue tape using the color sensor to stop
        redValue = tapeColorSensor.red();
        blueValue = tapeColorSensor.blue();
        while (opModeIsActive() && (blueValue < 400 && redValue < 400) ) {
            blueValue = tapeColorSensor.blue();
            redValue = tapeColorSensor.red();

            /*
             * Strafe left
             */
            leftFrontDrive.setPower(crawlPower);
            rightFrontDrive.setPower(-crawlPower);
            leftBackDrive.setPower(-crawlPower);
            rightBackDrive.setPower(crawlPower);

        }



        // =====================================================


        telemetry.addLine(
                "OpenLoop autonomous complete."
        );

        telemetry.update();
    }

    void launch() {
        // Spin up launcher motor to target velocity
        launcher.setVelocity(LAUNCHER_TARGET_VELOCITY);
        int VELOCITY_TOLERANCE = 50;

        ElapsedTime noColorTimer = new ElapsedTime();
        noColorTimer.reset();

        // Feed while opMode is active and HuskyLens detects the target color block
        while (opModeIsActive()) {
            HuskyLens.Block[] blocks = huskyLens.blocks();
            boolean colorDetected = false;

            for (HuskyLens.Block block : blocks) {
                if (targetColorId <= 0 || block.id == targetColorId) {
                    colorDetected = true;
                    break;
                }
            }

            if (colorDetected) {
                noColorTimer.reset();
            } else if (noColorTimer.seconds() > 1.5) {
                // Exit after no color block has been seen for 1.5 second (all pollen shot)
                telemetry.addData("HuskyLens", "No pollen/color detected. Finished shooting.");
                telemetry.update();
                break;
            }

            double currentVelocity = launcher.getVelocity();

            // Feed only when color block is detected AND launcher speed is within tolerance
            if (colorDetected && currentVelocity >= (LAUNCHER_TARGET_VELOCITY - VELOCITY_TOLERANCE)) {
                rgbLight.setPosition(LED_GREEN);
                windmillServo.setPower(1);
            } else {
                rgbLight.setPosition(LED_RED);
                windmillServo.setPower(0);
            }

            telemetry.addData("Launcher Target Velocity", LAUNCHER_TARGET_VELOCITY);
            telemetry.addData("Launcher Current Velocity", "%.1f", currentVelocity);
            telemetry.addData("Pollen Color Detected", colorDetected);
            telemetry.update();
        }

        // Clean up: turn off feeder, stop launcher motor, and reset status light
        windmillServo.setPower(0);
        launcher.setVelocity(0);
        rgbLight.setPosition(LED_RED);
    }
}
