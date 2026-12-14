package org.firstinspires.ftc.teamcode.components;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.RobotBase;

import static org.firstinspires.ftc.teamcode.debug.util.GeneralUtils.signClamp;

import java.util.Arrays;
import java.util.Objects;
import java.util.concurrent.TimeUnit;
import java.util.stream.Stream;

public class MecanumDrive {

    public DcMotorEx lf, lb, rf, rb;
    public double powerFactor = 1D; //Lower to slow down the speed

    public IMU imu;

    public static final double ROBOT_LENGTH_IN = 10.5;

    public MecanumDrive(DcMotorEx lf, DcMotorEx lb, DcMotorEx rf, DcMotorEx rb) {
        this.lf = lf;
        this.lb = lb;
        this.rf = rf;
        this.rb = rb;
        if (this.lf != null) {
            this.lf.setDirection(DcMotorSimple.Direction.REVERSE);
            this.lf.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        if (this.lb != null) {
            this.lb.setDirection(DcMotorSimple.Direction.REVERSE);
            this.lb.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        if (this.rf != null) {
            this.rf.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        if (this.rb != null) {
            this.rb.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
    }

    public MecanumDrive(HardwareMap map, String lf, String lb, String rf, String rb) {
        this(
            (DcMotorEx) safeGet(map, lf),
            (DcMotorEx) safeGet(map, lb),
            (DcMotorEx) safeGet(map, rf),
            (DcMotorEx) safeGet(map, rb)
        );
    }

    private static Object safeGet(HardwareMap map, String name) {
        try {
            return map.get(name);
        } catch (Exception e) {
            return null;
        }
    }


    /**
    Drive the mecanum system (WARNING: Not based on any units!)
     @param y Move forward and backward
     @param x Move left and right
     @param rotation Rotate
     */
    public void drive(float y, float x, float rotation) {
        //Based on an equation that determines proper power in each wheel for mecanum drive
        double rightFrontPower = powerFactor * (-rotation + (y - x));
        double rightBackPower = powerFactor * (-rotation + y + x);
        double leftFrontPower = powerFactor * (rotation + y + x);
        double leftBackPower = powerFactor * (rotation + (y - x));

        // Normalize wheel powers to be less than 1.0
        double max = Math.max(Math.abs(rightFrontPower), Math.abs(rightFrontPower));
        max = Math.max(max, Math.abs(leftBackPower));
        max = Math.max(max, Math.abs(rightBackPower));
        if (max > 1.0) {
            leftFrontPower /= max;
            rightFrontPower /= max;
            leftBackPower /= max;
            rightBackPower /= max;
        }

        if (rf != null) rf.setPower(rightFrontPower);
        if (rb != null) rb.setPower(rightBackPower);
        if (lf != null) lf.setPower(leftFrontPower);
        if (lb != null) lb.setPower(leftBackPower);
    }

    /**
     * Drive a certain amount of time <br>
     * ||WARNING: WILL PAUSE THREAD OF EXECUTION FOR THE TIME||
     * @param y Forward/Backwards
     * @param x Left/Right
     * @param time Time to drive in seconds
     */
    public void driveForSeconds(float y, float x, double time) {
        ElapsedTime timer = new ElapsedTime();
        while(timer.seconds() < time) {
            drive(y, x, 0);
        }
        drive(0, 0, 0);
    }

    /*
    Returns an array of all the motors: lf, lb, rf, rb (in that order) <br>
    Use for getAllMotors.forEach(n -> n.someDcMotorExMethod());
     */
    public Stream<DcMotorEx> getAllMotors() {
        return Stream.of(lf, lb, rf, rb).filter(Objects::nonNull);
    }

    /**
     * Sets the DcMotor.RunMode on all the mecanum motors
     * @param mode
     */
    public void setMode(DcMotor.RunMode mode) {
        if (lb != null) lb.setMode(mode);
        if (lf != null) lf.setMode(mode);
        if (rb != null) rb.setMode(mode);
        if (rf != null) rf.setMode(mode);
    }





    /*
    --------------------------------------
    Autonomous Specific Movement Functions
    --------------------------------------
     */

    /*
    Heading hold (opt-in): call lockHeading() once, then every moveBotInches
    uses the IMU to keep the robot pointed the same way it was when locked.

    Why: with equal power on all wheels this robot turns by itself while strafing
    (weight/motor differences). In PlayerDrive the driver fixes that with the right
    stick without noticing; in auto the code has to do it, continuously and smoothly.

    Steering = KP * (error - DAMPING * turnRate)
      KP       how hard it steers back per degree off
      DAMPING  eases off when it's already swinging back, so it doesn't overshoot (wobble)
    The turn rate is measured from the heading itself, so its sign always matches the error.
     */
    // Negative because on this robot the IMU's yaw direction is opposite to the pivot direction
    // (positive made it spin in circles). Tested values: -0.02 forward = straight.
    public static double HEADING_KP = -0.02;          // forward/back moves
    public static double STRAFE_HEADING_KP = -0.01;   // strafes (strafing reacts more, so gentler)
    public static double HEADING_DAMPING = 0.12;      // seconds. More = less wobble but slower to correct
    public static double MAX_HEADING_CORRECTION = 0.15;
    // Safety: if heading is off by more than this, stop steering for the rest of the move
    // so a wrong setting can never turn into a full spin.
    public static final double MAX_HEADING_ERROR_DEG = 25;
    public static final double RAMP_UP_SECONDS = 0.2;

    private boolean headingLocked = false;
    private double lockedHeading = 0;

    // For telemetry: how far off (degrees) the last move got at worst, and where it ended
    public double lastMoveMaxError = 0;
    public double lastMoveEndError = 0;

    public void lockHeading() {
        if (imu == null) return;
        lockedHeading = getHeading();
        headingLocked = true;
    }

    public void unlockHeading() {
        headingLocked = false;
    }

    public double getHeading() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }

    private static double wrap180(double deg) {
        while (deg > 180) deg -= 360;
        while (deg < -180) deg += 360;
        return deg;
    }

    private void setWheelPowers(double vertical, double pivot, double horizontal) {
        double rfP = powerFactor * (-pivot + (vertical - horizontal));
        double rbP = powerFactor * (-pivot + vertical + horizontal);
        double lfP = powerFactor * (pivot + vertical + horizontal);
        double lbP = powerFactor * (pivot + (vertical - horizontal));

        double max = Math.max(Math.max(Math.abs(rfP), Math.abs(rbP)), Math.max(Math.abs(lfP), Math.abs(lbP)));
        if (max > 1.0) { rfP /= max; rbP /= max; lfP /= max; lbP /= max; }

        rf.setPower(rfP);
        rb.setPower(rbP);
        lf.setPower(lfP);
        lb.setPower(lbP);
    }

    public static final double ticsPerInch = 38;
    public void moveBotInches(double distIN, double vertical, double pivot, double horizontal) {
        if (lf == null || lb == null || rf == null || rb == null) return;

        double targetTicks = Math.abs(distIN) * ticsPerInch;
        if (targetTicks <= 0) return;

        int startLf = lf.getCurrentPosition();
        int startRf = rf.getCurrentPosition();

        boolean holding = headingLocked && imu != null && pivot == 0;
        double kp = (horizontal != 0) ? STRAFE_HEADING_KP : HEADING_KP;

        ElapsedTime moveTimer = new ElapsedTime();
        double lastHeading = holding ? getHeading() : 0;
        double lastTime = 0;
        double turnRate = 0; // deg/sec, smoothed
        lastMoveMaxError = 0;
        lastMoveEndError = 0;

        // Start at half power, reach full within RAMP_UP_SECONDS so the wheels don't slip
        double startScale = holding ? 0.5 : 1.0;
        setWheelPowers(vertical * startScale, pivot, horizontal * startScale);

        while (!RobotBase.isStopRequested()) {
            double movedLf = Math.abs(lf.getCurrentPosition() - startLf);
            double movedRf = Math.abs(rf.getCurrentPosition() - startRf);
            double currentMoved = (horizontal != 0) ? movedLf : movedRf;

            if (currentMoved >= targetTicks) {
                break;
            }

            if (!holding) {
                Thread.yield();
                continue;
            }

            double now = moveTimer.seconds();
            double heading = getHeading();
            double error = wrap180(lockedHeading - heading);
            lastMoveEndError = error;
            lastMoveMaxError = Math.max(lastMoveMaxError, Math.abs(error));

            if (Math.abs(error) > MAX_HEADING_ERROR_DEG) {
                // Something's wrong (bad sign, IMU glitch): finish the move without steering
                holding = false;
                setWheelPowers(vertical, pivot, horizontal);
                continue;
            }

            // How fast the heading is changing (deg/sec), lightly smoothed to ignore sensor noise
            double dt = now - lastTime;
            if (dt > 0.001) {
                double rawRate = wrap180(heading - lastHeading) / dt;
                turnRate = 0.6 * turnRate + 0.4 * rawRate;
                lastHeading = heading;
                lastTime = now;
            }

            double correction = kp * (error - HEADING_DAMPING * turnRate);
            correction = Math.max(-MAX_HEADING_CORRECTION, Math.min(MAX_HEADING_CORRECTION, correction));

            double ramp = Math.min(1.0, 0.5 + 0.5 * now / RAMP_UP_SECONDS);
            setWheelPowers(vertical * ramp, correction, horizontal * ramp);
        }

        lf.setPower(0);
        lb.setPower(0);
        rf.setPower(0);
        rb.setPower(0);
    }

    public void moveBotDiagonal(double horizIN, double vertIN, double vertical, double horizontal) {
        double angle = Math.toDegrees(Math.atan(vertIN/horizIN));
        moveBotInches(Math.sqrt(Math.pow(horizIN, 2) + Math.pow(vertIN, 2)), vertical, 0, horizontal*((double)1/45)*(angle-45));
    }
    public void moveBotDiagonal(double horizIN, double vertIN) {
        moveBotDiagonal(horizIN, vertIN, signClamp(vertIN), signClamp(horizIN));
    }

    public static final double degConv = 0.73;
    // NEGATIVE DEGREES IS CLOCKWISE, POSITIVE IS COUNTERCLOCKWISE
    public void turnBot(double power, double degrees) {
        if (lf == null || lb == null || rf == null || rb == null) return;

        double distUnit = (ROBOT_LENGTH_IN) / (Math.cos(Math.toRadians(45)));
        double distIN = (Math.abs((distUnit * (degrees * 1.75)) / 90)) * degConv;
        double targetTicks = Math.abs(distIN * ticsPerInch);
        if (targetTicks <= 0) return;

        int startLf = lf.getCurrentPosition();
        int pivot = (degrees >= 0) ? 1 : -1;

        rf.setPower(power * (-pivot));
        rb.setPower(power * (-pivot));
        lf.setPower(power * (pivot));
        lb.setPower(power * (pivot));

        while (!RobotBase.isStopRequested()) {
            double movedLf = Math.abs(lf.getCurrentPosition() - startLf);
            if (movedLf >= targetTicks) {
                break;
            }
            Thread.yield();
        }

        lf.setPower(0);
        lb.setPower(0);
        rf.setPower(0);
        rb.setPower(0);
    }
}
