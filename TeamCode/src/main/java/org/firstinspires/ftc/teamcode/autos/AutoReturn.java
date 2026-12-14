package org.firstinspires.ftc.teamcode.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.AutoBase;
import org.firstinspires.ftc.teamcode.debug.util.Async;

@Autonomous(name = "AutoReturn", group = "Auto")
public class AutoReturn extends AutoBase {

    @Override
    public void start() {
        // return to base
        // Remember which way the robot faces at the start; every drive move keeps it pointed this way
        driveSystem.lockHeading();
        // Spin up launcher and wait longer for it to reach full velocity
        telemetry.addLine("HAYDAN IS REALLY COOl");
        telemetry.update();
        launcher.applyVelocity(1570);
        Async.sleep(5000); // ~
        // s for spinner to reach speed
        telemetry.addData("Hayden is ", "lil bro");
        telemetry.update();
        // Open stopper using 0.0 (since 0.6 closed it) and KEEP IT OPEN while shooting
        stopper.applyPosition(0.0);
        Async.sleep(300);

        // Run feed to shoot all balls
        runFeed();
        Async.sleep(5000);
        stopFeed();
        stopShoot();

        driveSystem.powerFactor = 1.0; // same as PlayerDrive (0.5 moves = half stick)
        // Move 2 feet to the right
        telemetry.addLine("hiya");
        telemetry.update();
        driveSystem.moveBotInches(5, -0.5, 0, 0);
        showHeading("Fwd 5in");
        Async.sleep(200);
        driveSystem.moveBotInches(24, 0, 0, 0.5);
        showHeading("Strafe 24in");
        Async.sleep(200);
        telemetry.addLine("Passed Check 1");
        telemetry.update();
        // Move 8 ft forward
        driveSystem.moveBotInches(53, -0.5, 0, 0);
        showHeading("Fwd 58in");
        Async.sleep(200);
        telemetry.addLine("Passed Check 2");
        telemetry.update();
        // Move 2 feet to the right
        driveSystem.moveBotInches(10, 0, 0, 0.5);
        showHeading("Strafe 10in");
        Async.sleep(200);
        telemetry.addLine("Passed Check 3");
        telemetry.update();
    }

    // Adds a line that stays on the Driver Hub screen: how many degrees off the robot got during the move
    private void showHeading(String moveName) {
        telemetry.log().add(String.format(java.util.Locale.US, "%s: worst %.1f deg, ended %.1f deg",
                moveName, driveSystem.lastMoveMaxError, driveSystem.lastMoveEndError));
        telemetry.update();
    }

    @Override
    public void stop() {
        Async.stopAll();
    }

}
