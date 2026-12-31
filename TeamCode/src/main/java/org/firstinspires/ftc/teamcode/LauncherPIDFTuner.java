package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.gamepad.PanelsGamepad;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

/**
 * PIDF Tuning & Rapid-Fire Testing OpMode for the goBILDA Bio-Buzz StarterBot launcher.
 *
 * Uses FTControl Panels for live graphing of Target Velocity, Actual Velocity, and Error,
 * as well as live tuning of PIDF constants without re-uploading code.
 *
 * Controls (Gamepad 1):
 *   - Right Bumper (hold): Spin up launcher wheel to targetVelocity
 *   - Right Trigger (> 0.5): Run windmill feeder servo (gated by velocity threshold)
 *   - A Button (hold): Force windmill feeder servo ON regardless of velocity
 */
@Configurable
@TeleOp(name = "Launcher PIDF Tuner", group = "Testing")
public class LauncherPIDFTuner extends OpMode {

    // --- Live-tunable parameters via Panels ---
    public static double kP = 70.0;  // tuned 12/28/26
    public static double kI = 0.0;
    public static double kD = 0.0;
    public static double kF = 12.8; // Starting estimate for 1:1 Yellow Jacket motor (tuned 12/28/26)

    public static double targetVelocity = 1120.0;   // ticks/sec (~2680 RPM)
    public static double feedThresholdOffset = 75.0; // Allow feeding above (targetVelocity - offset)

    public static double windmillOffPos = 0.5;  // Adjust to match your servo's stopped position
    public static double windmillFeedPos = 1.0; // Adjust to match your servo's feed position

    // --- Hardware ---
    private DcMotorEx launcher;
    private CRServo windmill;
    private VoltageSensor batteryVoltageSensor;
    private TelemetryManager panelsTelemetry;

    // Track last applied PIDF to avoid unnecessary I2C writes every loop
    private double lastP = Double.NaN;
    private double lastI = Double.NaN;
    private double lastD = Double.NaN;
    private double lastF = Double.NaN;

    @Override
    public void init() {
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // Optional feeder servo (wrapped so the OpMode still runs if you unplug it)
        try {
            windmill = hardwareMap.get(CRServo.class, "windmillServo");
            //windmill.setPosition(windmillOffPos);
            windmill.setPower(0);
        } catch (IllegalArgumentException e) {
            windmill = null;
        }

        batteryVoltageSensor = hardwareMap.get(VoltageSensor.class, "Control Hub");

        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();

        applyPIDFIfChanged();

        telemetry.addLine("Launcher PIDF Tuner Initialized.");
        telemetry.addLine("Hold RB to spin up, RT to feed (when at speed), A to force feed.");
        telemetry.update();
    }

    @Override
    public void loop() {
        // Update motor PIDF coefficients live when changed in Panels
        applyPIDFIfChanged();

        // Combined gamepad (physical gamepad1 + web gamepad from panels.bylazar.com)
        Gamepad activeGamepad = PanelsGamepad.INSTANCE.getFirstManager().asCombinedFTCGamepad(gamepad1);

        // Launcher control
        boolean spinRequested = activeGamepad.right_bumper;
        double commandedTarget = spinRequested ? targetVelocity : 0.0;
        launcher.setVelocity(commandedTarget);

        // Read feedback
        double actualVelocity = launcher.getVelocity();
        double error = commandedTarget - actualVelocity;
        double voltage = (batteryVoltageSensor != null) ? batteryVoltageSensor.getVoltage() : 0.0;
        double minFeedVelocity = targetVelocity - feedThresholdOffset;

        // Feeder control (velocity-gated rapid shooting)
        boolean readyToFeed = spinRequested && (actualVelocity >= minFeedVelocity);
        boolean feedRequested = activeGamepad.right_trigger > 0.5;
        boolean forceFeed = activeGamepad.a;

        if (windmill != null) {
            if ((feedRequested && readyToFeed) || forceFeed) {
                //windmill.setPosition(windmillFeedPos);
                windmill.setPower(1);
            } else {
                //windmill.setPosition(windmillOffPos);
                windmill.setPower(0);
            }
        }

        // --- Panels Live Graphing ---
        panelsTelemetry.addData("Target Velocity", commandedTarget);
        panelsTelemetry.addData("Actual Velocity", actualVelocity);
        panelsTelemetry.addData("Error", error);
        panelsTelemetry.addData("Battery Voltage", voltage);
        panelsTelemetry.update(telemetry);

        // --- Standard Driver Station Telemetry ---
        telemetry.addData("Target (ticks/s)", "%.1f", commandedTarget);
        telemetry.addData("Actual (ticks/s)", "%.1f", actualVelocity);
        telemetry.addData("Error (ticks/s)", "%.1f", error);
        telemetry.addData("Ready to Feed", readyToFeed ? "YES" : "NO");
        telemetry.addData("Battery (V)", "%.2f", voltage);
        telemetry.addData("PIDF", "P=%.3f I=%.3f D=%.3f F=%.3f", kP, kI, kD, kF);
        telemetry.update();
    }

    private void applyPIDFIfChanged() {
        if (kP != lastP || kI != lastI || kD != lastD || kF != lastF) {
            launcher.setVelocityPIDFCoefficients(kP, kI, kD, kF);
            lastP = kP;
            lastI = kI;
            lastD = kD;
            lastF = kF;
        }
    }
}
