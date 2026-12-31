/*   MIT License
 *   Copyright (c) [2026] [Base 10 Assets, LLC]
 *
 *   Permission is hereby granted, free of charge, to any person obtaining a copy
 *   of this software and associated documentation files (the "Software"), to deal
 *   in the Software without restriction, including without limitation the rights
 *   to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 *   copies of the Software, and to permit persons to whom the Software is
 *   furnished to do so, subject to the following conditions:

 *   The above copyright notice and this permission notice shall be included in all
 *   copies or substantial portions of the Software.

 *   THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 *   IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 *   FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 *   AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 *   LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 *   OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 *   SOFTWARE.
 */

package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor; // CHub's internal voltage sensor
import com.qualcomm.robotcore.hardware.IMU; // CHub's internal IMU
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import com.qualcomm.robotcore.hardware.DistanceSensor; // REV 2m Distance Sensor
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import com.qualcomm.robotcore.hardware.AnalogInput; // Swyft Ranger Sensor
import com.qualcomm.hardware.rev.RevColorSensorV3; // REV color sensor
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

/*
 * This file includes a teleop (driver-controlled) file for the goBILDA® StarterBot with Mecanum
 * Wheels for the 2026-2027 FIRST® Tech Challenge. On top of a mecanum wheel drivetrain, it uses
 * one motor driving an intake roller, two servos which pull elements out of corners, and a high-speed
 * launcher motor.
 *
 * Likely the most niche concept we'll use in this example is closed-loop motor velocity control.
 * This control method reads the current speed as reported by the motor's encoder and applies a varying
 * amount of power to reach, and then hold a target velocity. The FTC SDK calls this control method
 * "RUN_USING_ENCODER". This contrasts to the default "RUN_WITHOUT_ENCODER" where you control the power
 * applied to the motor directly.
 * Since the dynamics of a launcher wheel system varies greatly from those of most other FTC mechanisms,
 * we will also need to adjust the "PIDF" coefficients with some that are a better fit for our application.
 */

@TeleOp(name = "Ryder's 1P Teleop", group = "StarterBot")
//@Disabled
public class BioBuzzStarterbotTeleopMecanum extends OpMode {

    // Declare OpMode members.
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
    private DistanceSensor intakeDistance; // REV 2m distance sensor in the intake to detect pollen
    private AnalogInput rearDistance; // Swyft ranger LIDAR sensor at back of robot to detect field wall
    //private NormalizedColorSensor tapeColorSensor =
    private ColorSensor tapeColorSensor; // REV color sensor pointed at the field mats to detect color tape for parking
    //private AnalogInput floodgateSensor; // goBILDA power switch can report current draw


    /*
     * These two variables are used to control the velocity of the launcher motor.
     * They are both in encoder ticks per second. The motors we use in the FIRST Tech Challenge
     * have encoders with a resolution of 28 ticks per revolution. We can convert this to RPM
     * by dividing the value by 28, to get to revolutions per second, before multiplying by 60
     * to get revolutions per minute.
     * We pass the target velocity variable to our motor to set the goal. We use the min velocity
     * in the launch() function to only run the windmill servo when the motor is spinning fast
     * enough to make a successful throw.
     */
    public final int LAUNCHER_TARGET_VELOCITY = 1120; //May need to be updated


    /*
     * These four variables store the power we need to apply to the motors. In other cases, we may
     * choose to declare these variables inside the mecanumDrive() function, instead we declare them
     * here so that we can access them in our main loop for telemetry.
     */
    double leftFrontPower;
    double rightFrontPower;
    double leftBackPower;
    double rightBackPower;

    // Create a variable to set to the intake.
    double intakePower;

    // Define LED colors as named constants for easy readability
    // (Fine-tune these values using goBILDA's PWM spectrum chart)
    //static final double LED_OFF    = 0.000;
    static final double LED_RED    = 0.279;
    //static final double LED_YELLOW = 0.388;
    static final double LED_GREEN  = 0.500;


    // Swyft Ranger sensor: Default 20-degree mode range constants (in inches)
    private static final double MIN_VOLTAGE = 0.1;
    private static final double MAX_VOLTAGE = 3.2;
    private static final double MIN_INCHES = 2.0;
    private static final double MAX_INCHES = 60.0; // Change to 40.0 for 15° mode or 120.0 for 27° mode

    /*
    // Use 80.0 for the V2 Floodgate Switch (use 40.0 if you have the older V1)
    private static final double MAX_CURRENT_AMPS = 40.0;
    private static final double MAX_FLOODGATE_VOLTAGE = 3.3;
    */

    /*
     * Code to run ONCE when the driver presses INIT
     */
    @Override
    public void init() {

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
        intakeDistance = hardwareMap.get(DistanceSensor.class, "intakeDistanceSensor");
        rearDistance = hardwareMap.get(AnalogInput.class, "backDistanceSensor");
        tapeColorSensor = hardwareMap.get(RevColorSensorV3.class, "revColorSensor");
        //floodgateSensor = hardwareMap.get(AnalogInput.class, "floodgateCurrent");


        // Initialize the Control Hub's built-in voltage sensor
        controlHubVoltageSensor = hardwareMap.get(VoltageSensor.class, "Control Hub");

        // Retrieve the IMU from the hardware map
        imu = hardwareMap.get(IMU.class, "imu");

        // Define how the CHub is physically mounted on the robot.
        // (Options: UP, DOWN, LEFT, RIGHT, FORWARD, BACKWARD)
        RevHubOrientationOnRobot orientationOnRobot = new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                RevHubOrientationOnRobot.UsbFacingDirection.UP
        );

        // Initialize the IMU with those mounting parameters
        imu.initialize(new IMU.Parameters(orientationOnRobot));

        /*
         * To drive forward, most robots need the motor on one side to be reversed,
         * because the axles point in opposite directions. Pushing the left stick forward
         * MUST make robot go forward. So adjust these two lines based on your first test drive.
         * Note: The settings here assume direct drive on left and right wheels. Gear
         * Reduction or 90 Deg drives may require direction flips
         */
        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE); // This is normally REVERSE, but this 15073 build has a drivetrain gear in the opposite orientation to the kit build instructions
        rightFrontDrive.setDirection(DcMotor.Direction.REVERSE); // This is normally FORWARD, but this 15073 build has a drivetrain gear in the opposite orientation to the kit build instructions
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);

        /*
         * Setting zeroPowerBehavior to BRAKE enables a "brake mode". This causes the motor to
         * slow down much faster when it is coasting. This creates a much more controllable
         * drivetrain. As the robot stops much quicker.
         */
        leftFrontDrive.setZeroPowerBehavior(BRAKE);
        rightFrontDrive.setZeroPowerBehavior(BRAKE);
        leftBackDrive.setZeroPowerBehavior(BRAKE);
        rightBackDrive.setZeroPowerBehavior(BRAKE);
        intake.setZeroPowerBehavior(BRAKE);

        /*
         * Here we set our launcher to the RUN_USING_ENCODER runmode.
         * If you notice that you have no control over the velocity of the motor, it just jumps
         * right to a number much higher than your set point, make sure that your encoders are plugged
         * into the port right beside the motor itself. And that the motors polarity is consistent
         * through any wiring.
         */

        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));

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

        /*
         * Tell the driver that initialization is complete.
         */
        telemetry.addData("Status", "Initialized");
    }

    /*
     * Code to run REPEATEDLY after the driver hits INIT, but before they hit START
     */
    @Override
    public void init_loop() {
    }

    /*
     * Code to run ONCE when the driver hits START
     */
    @Override
    public void start() {
    }

    /*
     * Code to run REPEATEDLY after the driver hits START but before they hit STOP
     */
    @Override
    public void loop() {

        /*
         * Here we call a function called mecanumDrive. The mecanumDrive function takes the input from
         * the joysticks, and applies power to the drive motors to move the robot as requested
         * by the driver. Moving the left joystick forwards/back moves all motors forwards/back,
         * moving the right joystick left/right rotates the robot clockwise or counterclockwise,
         * and moving the left joystick left moves the motors in the right way to create a sideways
         * "strafe" movement. Combinations of these inputs can be used to create more complex maneuvers.
         * Note, moving the joystick forward on most gamepads results in a negative signal, so
         * we invert it before passing it to the function.
         */
        mecanumDrive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);

        /*
         * Set the intake power variable to equal the right trigger, minus the left trigger.
         * Each trigger outputs a signal from 0-1, with 0 as fully released, and 1 fully depressed.
         * This gives us proportional control of the intake speed. The speed increases as we pull
         * the right trigger further. It's occasionally helpful to be able to reverse the intake,
         * so we also factor in the left trigger. If the left trigger is fully depressed,
         * the intakePower variable will be -1. If the right trigger is fully depressed, the variable
         * will be 1. If the driver pulls both triggers, the intake will remain off.
         * We use this technique (creating a variable, and setting it to our control inputs) to
         * allow us to avoid setting the same motors/servos power more than once per loop. That can
         * create erratic behavior.
         */
        intakePower = gamepad1.right_trigger - gamepad1.left_trigger;

        launch();

        /*
         * Here we set our intake motor and servos to their intake power. The order of operations
         * here is important though. The gamepad triggers define the starting point for the intake
         * power variable in each loop of our code, but inside our launch function we also sometimes
         * change the intake power. So we need to give our launch function a chance to modify the
         * variable before we write it to our motor and servos.
         */

        intake.setPower(intakePower);
        leftIntakeServo.setPower(intakePower);
        rightIntakeServo.setPower(intakePower);

        // IMU Reset: Press Y (or Triangle) on Gamepad 1 to reset heading to 0
        if (gamepad1.y) {
            imu.resetYaw();
        }

        // Read the robot's orientation and extract the Yaw (Heading)
        YawPitchRollAngles orientation = imu.getRobotYawPitchRollAngles();
        double headingDegrees = orientation.getYaw(AngleUnit.DEGREES);

        // Display the heading on the Driver Station
        telemetry.addData("Heading (Degrees)", "%.2f", headingDegrees);
        telemetry.addLine("Press Y on Gamepad 1 to reset heading to 0");
        telemetry.addLine();

        // Read the Intake distance sensor in inches, hopefully detecting pollen
        double distanceInInches = intakeDistance.getDistance(DistanceUnit.INCH); // Format to 2 decimal places and send to the Driver Hub
        telemetry.addData("Intake Distance (in)", "%.2f", distanceInInches);

        // Run the intake for 2 seconds when pollen is detected
        ElapsedTime autoIntakeTimer = new ElapsedTime();
        if (distanceInInches <=9) {
            telemetry.addLine("AUTO Intake!");

            autoIntakeTimer.reset();
            while (autoIntakeTimer.seconds() <= 1.5) {
                intake.setPower(-1);
                leftIntakeServo.setPower(-1);
                rightIntakeServo.setPower(-1);
            }


        } else {
            telemetry.addLine("Intake CLEAR.");
        }
        telemetry.addLine();

        /*
         * Rear distance sensor: Read the raw analog voltage
         * and display on the Driver Station via telemetry.
         */
        double voltage = rearDistance.getVoltage();

        // Convert distance sensor voltage to inches using linear interpolation
        double distanceInches = MIN_INCHES + ((voltage - MIN_VOLTAGE) / (MAX_VOLTAGE - MIN_VOLTAGE)) * (MAX_INCHES - MIN_INCHES);

        // Output to telemetry (formatted to 2 decimal places)
        //telemetry.addData("Raw Voltage (V)", "%.3f", voltage);
        telemetry.addData("Rear Distance (in)", "%.2f", distanceInches);
        telemetry.addLine();

        /*
         * Show RGB color readings on the Driver Station via telemetry.
         */
        int redValue = tapeColorSensor.red();
        int blueValue = tapeColorSensor.blue();
        telemetry.addData("Red: ", redValue);
        telemetry.addData("Blue: ", blueValue);

        if (redValue >=400) {
            telemetry.addLine("RED Tape!");
        } else if (blueValue >=400) {
            telemetry.addLine("BLUE Tape!");
        } else {
            telemetry.addLine("NO Tape Detected...");
        }
        telemetry.addLine();

        /*
         * Show motor powers on the Driver Station via telemetry.
         */
        // telemetry.addData("Motors", "left (%.2f), right (%.2f)", leftFrontPower, rightFrontPower);
        // telemetry.addData("Triggers", "left (%.2f, right (%.2f)",gamepad1.left_trigger, gamepad1.right_trigger);
        // telemetry.addLine();

        // Show shooter wheel velocity on the Driver Station via telemetry
        telemetry.addData("Shooter Velocity: ", launcher.getVelocity());
        telemetry.addLine();

        // Read the current battery voltage
        double currentVoltage = controlHubVoltageSensor.getVoltage();

        // Check if the voltage is below 11V
        if (currentVoltage < 11.0) {
            telemetry.addData("WARNING", "LOW RESTING BATTERY! (%.2f V)", currentVoltage);
        } else {
            telemetry.addData("Battery Status", "OK (%.2f V)", currentVoltage);
        }
        telemetry.addLine();

        /*

        Report the Floodgate power switch current draw


        double peakCurrentAmps = 0.0;
        // Read the raw analog Floodgate voltage (0.0V to 3.3V)
        double floodgateVoltage = floodgateSensor.getVoltage();
        // Convert voltage to current in Amps
        double currentAmps = (floodgateVoltage / MAX_VOLTAGE) * MAX_CURRENT_AMPS;

        // Track the highest spike seen during the match
        if (currentAmps > peakCurrentAmps) {
            peakCurrentAmps = currentAmps;
            telemetry.addLine("FYI: close to 40amps is dangerous!");
        }
        */

        telemetry.update(); // update the data to the Driver Station

    }

    /*
     * Code to run ONCE after the driver hits STOP
     */
    @Override
    public void stop() {
    }

    void mecanumDrive(double forward, double strafe, double rotate) {
        leftFrontPower = forward + strafe + rotate;
        rightFrontPower = forward - strafe - rotate;
        leftBackPower = forward - strafe + rotate;
        rightBackPower = forward + strafe - rotate;

        double max = Math.max(Math.abs(leftFrontPower), Math.abs(rightFrontPower));
        max = Math.max(max, Math.abs(leftBackPower));
        max = Math.max(max, Math.abs(rightBackPower));

        if (max > 1.0) {
            leftFrontPower /= max;
            rightFrontPower /= max;
            leftBackPower /= max;
            rightBackPower /= max;
        }

        /*
         * Send calculated power to wheels
         */
        leftFrontDrive.setPower(leftFrontPower);
        rightFrontDrive.setPower(rightFrontPower);
        leftBackDrive.setPower(leftBackPower);
        rightBackDrive.setPower(rightBackPower);
    }

    void launch() {
        // Get the current velocity of the launcher motor
        double currentVelocity = launcher.getVelocity(); // Check if the current velocity has reached the target (within tolerance)

        //public final int LAUNCHER_MIN_VELOCITY = 1120;
        int VELOCITY_TOLERANCE = 50;
        if (currentVelocity >= (LAUNCHER_TARGET_VELOCITY - VELOCITY_TOLERANCE)) { // Target reached -> Set light to Solid Green
            rgbLight.setPosition(LED_GREEN);
        } else { // Target not reached -> Set light to Solid Red
            rgbLight.setPosition(LED_RED); }


            /*
         * Calling gamepad1.right_bumper returns a boolean which will be true if the bumper is
         * held down, and false if it is not. Notably, this will continue to be true for every
         * cycle of our code that the driver holds down that bumper.
         * The first step of our launch() function is checking to see if the user is currently
         * holding down the right gamepad. If they are, then we want to start spinning up the launcher.
         * Otherwise, we start spinning the launcher down.
         */
        if (gamepad1.right_bumper) {
            launcher.setVelocity(LAUNCHER_TARGET_VELOCITY);
        } else {
            launcher.setVelocity(0);
            // launcher.setVelocity(LAUNCHER_TARGET_VELOCITY/2);  // This keeps the launcher at half speed, ready to quickly spin up and shoot
        }

        /*
         * Here we ask if the driver is currently pressing the dPad to enable the
         * windmill servo to start feeding the elements into the launcher motor. We also
         * add some power to the intake power. This can sometimes help dislodge stuck elements from
         * inside the hopper.
         */
        if (gamepad1.dpad_up) {
            windmillServo.setPower(1); // Feed impeller forward
            intakePower -= 0.5;
        } else if (gamepad1.dpad_down) {
            windmillServo.setPower(-1); // Reverse impeller backward
            intakePower -= 0.5;
        } else {
            windmillServo.setPower(0);
        }
    }
}