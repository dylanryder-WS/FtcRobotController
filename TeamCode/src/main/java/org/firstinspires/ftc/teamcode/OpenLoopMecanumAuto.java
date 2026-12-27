package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

@Autonomous(name = "Hard-Coded Paths: AudienceSide")
public class OpenLoopMecanumAuto extends LinearOpMode {

    @Override
    public void runOpMode() {

        OpenLoopBackend bot =
                new OpenLoopBackend(
                        this,
                        OpenLoopBackend.DriveType.MECANUM
                );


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
        bot.backward(12);
        bot.strafeRight(30);
        bot.backward(24*3.5);
        bot.turn(-90);
        bot.backward(12);



        // =====================================================


        telemetry.addLine(
                "OpenLoop autonomous complete."
        );

        telemetry.update();
    }
}