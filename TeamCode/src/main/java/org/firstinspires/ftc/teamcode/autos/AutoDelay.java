package org.firstinspires.ftc.teamcode.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.AutoBase;
import org.firstinspires.ftc.teamcode.debug.util.Async;

@Autonomous(name = "AutoDelay", group = "Auto")
public class AutoDelay extends AutoBase {

    @Override
    public void start() {
        // return to base
        // Spin up launcher and wait longer for it to reach full velocity
        Async.sleep(12000); // wait 12s before spinning
        launcher.applyVelocity(1570);
        Async.sleep(5000); // 5~s for spinner to reach speed
        // Open stopper using 0.0 (since 0.6 closed it) and KEEP IT OPEN while shooting
        stopper.applyPosition(0.0);
        Async.sleep(300);

        // Run feed to shoot all balls
        runFeed();
        Async.sleep(5000);
        stopFeed();
        stopShoot();

        // 0.7 * 0.5 = 0.35 wheel power: quicker than before, still controlled
        driveSystem.powerFactor = 0.7;
        // Move 2 feet forward
        telemetry.addLine("Moving Close");
        telemetry.update();
        driveSystem.moveBotInches(10, -0.5, 0, 0);
        Async.sleep(200);
        telemetry.addLine("Passed Check 1");
        telemetry.update();
        // Move 2 ft right
        driveSystem.moveBotInches(32, 0, 0, -0.5);
        Async.sleep(200);
    }

    @Override
    public void stop() {
        Async.stopAll();
    }

}
