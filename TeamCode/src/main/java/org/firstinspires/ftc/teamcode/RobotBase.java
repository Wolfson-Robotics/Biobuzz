package org.firstinspires.ftc.teamcode;

import android.os.Environment;

import com.arcrobotics.ftclib.controller.PIDController;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.ImuOrientationOnRobot;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.hardware.sparkfun.SparkFunOTOS;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.components.Turret;
import org.firstinspires.ftc.teamcode.components.Roller;
import org.firstinspires.ftc.teamcode.components.MecanumDrive;
import org.firstinspires.ftc.teamcode.components.RollerEx;
import org.firstinspires.ftc.teamcode.components.ServoEx;
import org.firstinspires.ftc.teamcode.components.camera.VisionPortalCamera;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.Optional;
import java.util.concurrent.atomic.AtomicBoolean;

public abstract class RobotBase extends OpMode {

    //Components
    public MecanumDrive driveSystem;
    public RollerEx launcher;
    public Turret turret;
    public Roller<DcMotor> intake, transfer, lTransport, rTransport;
    public ServoEx<Servo> stopper;
    public DcMotor driveEncoder;
    public DcMotor strafeEncoder;
    public VisionPortalCamera camera;
    public AprilTagProcessor aTagProc;

    public IMU imu;
    public GoBildaPinpointDriver pinpoint;

    //Storage/Files
    protected final String storagePath = Environment.getExternalStorageDirectory().getPath();
    protected final String logsPath = storagePath + "/Logs/";

    PIDFCoefficients launcherPIDF = new PIDFCoefficients(167, 0, 0, 13.3);

    public double FAR_VELOCITY = 1350;
    public double CLOSE_VELOCITY = 1400;
    public final int BLUE_TAG = 20, RED_TAG = 24, GPP_TAG = 22, PGP_TAG = 22, PPG_TAG = 23;
    public final double FieldX = 144; // X in inches
    public final double FieldY = 144; // Y in inches
    public final double[][] tipperBlue = {
            {36, 30}, // X, Y in inches side facing the origin
            {36, 96} // X, Y in inches side facing away from the origin
    };
    public final double[][] tipperRed = {
            {84, 30}, // X, Y in inches
            {84, 96}
    };
    public double[] Position = new double[3]; // x, y, heading
    public static final AtomicBoolean stopRequested = new AtomicBoolean(false);

    //If overriding init(), make to sure call super.init();
    @Override
    public void init() {
        stopRequested.set(false);
        driveSystem = new MecanumDrive(hardwareMap, "lf_drive", "lb_drive", "rf_drive", "rb_drive");

        launcher = new RollerEx(hardwareMap, "launcher");
        launcher.swapDirection();
        launcher.motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, launcherPIDF);
        launcher.MAX_POWER = 1;

        // The goBILDA Pinpoint is our IMU (no Control Hub IMU is used).
        // Look it up by type so it works regardless of its name in the robot config.
        java.util.List<GoBildaPinpointDriver> pinpoints = hardwareMap.getAll(GoBildaPinpointDriver.class);
        if (pinpoints.isEmpty()) {
            throw new IllegalStateException("No goBILDA Pinpoint found in the active robot configuration");
        }
        pinpoint = pinpoints.get(0);
        pinpoint.setPosY(0, DistanceUnit.INCH);
        pinpoint.setPosX(-1.75, DistanceUnit.INCH);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD);
        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.REVERSED,
                GoBildaPinpointDriver.EncoderDirection.REVERSED
        );
        pinpoint.resetPosAndIMU();

        turret = new Turret((DcMotorEx) hardwareMap.get("aimer"));
        turret.Position = Position;
        turret.tipperBlue = tipperBlue;
        turret.tipperRed = tipperRed;
        turret.TICKS_PER_REV = 537.7;
        turret.GEAR_RATIO = 92.0 / 200.0;
        turret.MAX_POWER = 0.5;

        transfer = new Roller<>(hardwareMap, "transfer");
        transfer.swapDirection();
        transfer.MAX_POWER = 0.6;
        lTransport = new Roller<>(hardwareMap, "left transport");
        lTransport.swapDirection();
        lTransport.MAX_POWER = 0.8;
        rTransport = new Roller<>(hardwareMap, "right transport");
        rTransport.swapDirection();
        rTransport.MAX_POWER = 0.8;

        stopper = new ServoEx<>(hardwareMap, "stopper");
        stopper.swapDirection();
        stopper.MIN_POSITION = 0.0; //Closed
        stopper.MAX_POSITION = 0.6; //Open
        stopper.applyPosition(stopper.MIN_POSITION); // Default starting position for all opmodes

        intake = new Roller<>(hardwareMap, "intake");
        intake.swapDirection();
    }

    //By default this will not be called in init() of base, so extending classes have to call it to use it
    public void initCamera() {
        aTagProc = AprilTagProcessor.easyCreateWithDefaults();
        camera = VisionPortalCamera.createVisionPortalCamera(
                hardwareMap.get(WebcamName.class, "Webcam 1"),
                aTagProc
        );
    }

    @Override
    public void stop() {
        stopRequested.set(true);
        super.stop();
    }

    public static boolean isStopRequested() {
        return stopRequested.get();
    }



    /*
    -------
    Voltage
    -------
     */
    public static final double NOMINAL_VOLTAGE = 14; //TODO: Check battery voltage
    public static final double TOP_SCALE_FACTOR = 1.4; //140%
    public static final double NO_VOLTAGE = -1;
    protected double scaleVoltPF() {
        double currentVoltage = getVoltage();
        if (currentVoltage == NO_VOLTAGE) return 1.; //There's gotta be a better way to do this
        return Math.min((NOMINAL_VOLTAGE / currentVoltage), TOP_SCALE_FACTOR);
    }

    // temporary
    protected double scaleVoltPF(double currVoltage) {
        double currentVoltage = currVoltage;
        if (currentVoltage == NO_VOLTAGE) return 1.; //There's gotta be a better way to do this
//        return Math.min((NOMINAL_VOLTAGE / currentVoltage), TOP_SCALE_FACTOR);
        return NOMINAL_VOLTAGE/currentVoltage;
    }
    public VoltageSensor getVoltageSensor() {
        return hardwareMap.voltageSensor.get("Control Hub");
    }
    public double getVoltage() {
        return Optional.ofNullable(getVoltageSensor()).map(VoltageSensor::getVoltage).orElse(NO_VOLTAGE);
    }

}
