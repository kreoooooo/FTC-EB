package org.firstinspires.ftc.teamcode;



import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.CRServo;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;
import org.firstinspires.ftc.teamcode.subsystem.Hubs;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.device.AbsoluteAnalogEncoder;

import org.firstinspires.ftc.teamcode.subsystem.Intake;

import org.firstinspires.ftc.teamcode.subsystem.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystem.Shooter;
import org.firstinspires.ftc.teamcode.utilities.BasicFilter;
import org.firstinspires.ftc.teamcode.utilities.RunningAverageFilter;

import java.util.List;

@Config
public class robot {
    private static robot inst;

    public static void init(HardwareMap hardwareMap, Telemetry telemetry) {
        inst = new robot();
        inst.hardwareMap = hardwareMap;
    }

    public enum Mode {
        AUTO,
        TELEOP
    }

    public enum Alliance {
        RED, BLUE
    }

    // alliance settings
    public static Alliance alliance = Alliance.BLUE;
    public static Mode mode = Mode.AUTO;

    // hardware (besides dt, managed by pedro)
    public MotorEx shooter;



    public MotorEx intake;
    public ServoEx rampLeft, rampRight;







    // hubs
    public List<LynxModule> lynxModules;
    public HardwareMap hardwareMap;

    // Subsystems registered with the SolversLib scheduler
    public Hubs hubs;
    public MecanumDrive drive;



    // for writing logs
    public MultipleTelemetry flightRecorder;

    // for feedforward
    //private double lastMeasuredVoltage = IDEAL_VOLTAGE;



    public static robot get() {
        return inst;
    }

    private robot() {}

    public void reset() {
        /*Turret.targetPower = 0.0;
        turret.setMode(Turret.Mode.RAW);
        Turret.mode = Turret.Mode.RAW;
        Turret.lastMode = Turret.Mode.RAW;
        turretLeft.set(0.0);
        turretRight.set(0.0);
        if (!turretTuningOnly) {
            intake.setMode(Intake.Mode.OFF);
            intake.closeLatch();
            descorer.setMode(Descorer.Mode.STORE);
            shooter.setPower(0.0);
        }

         */
    }

    /*public robot init(Mode mode, Pose pose, HardwareMap map, Telemetry t) {
        return init(mode, pose, map, t);
    }

     */

    public robot init(Mode mode, Pose pose, HardwareMap map, Telemetry t
                       ) {

        CommandScheduler.getInstance().reset();


        robot.mode = mode;
        hardwareMap = map;
        lynxModules = map.getAll(LynxModule.class);
        lynxModules.forEach(x -> {
            x.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        });


        // The encoder socket may belong to a drive motor. loadAngle() supplies
        // a software zero without changing that motor's power or run mode.

        // Opposing continuous-rotation servos drive the turret together.
        //how to config???
        /*turretLeft = new CRServo(map, TURRET_LEFT);
        turretRight = new CRServo(map, TURRET_RIGHT);
        turretLeft.setInverted(TURRET_LEFT_REVERSED);
        turretRight.setInverted(TURRET_RIGHT_REVERSED);\

         */

        t.setDisplayFormat(Telemetry.DisplayFormat.HTML);
        flightRecorder = new MultipleTelemetry(t);
        hubs = new Hubs();

        //lastMeasuredVoltage = IDEAL_VOLTAGE;

        /*if (!turretTuningOnly) {
            batterySensor = map.getAll(VoltageSensor.class).iterator().next();
            lastMeasuredVoltage = batterySensor.getVoltage();
            batteryFilter.updateValue(IDEAL_VOLTAGE / Math.max(lastMeasuredVoltage, MIN_FEEDFORWARD_VOLTAGE));

            shooterLeft = new MotorEx(map, SHOOTER_LEFT);
            shooterRight = new MotorEx(map, SHOOTER_RIGHT);
            shooterLeft.setInverted(SHOOTER_LEFT_REVERSED);
            shooterRight.setInverted(SHOOTER_RIGHT_REVERSED);
            shooterLeft.setRunMode(Motor.RunMode.RawPower);
            shooterRight.setRunMode(Motor.RunMode.RawPower);

            intakeLeft = new MotorEx(map, INTAKE_LEFT);
            intakeRight = new MotorEx(map, INTAKE_RIGHT);
            intakeLeft.setInverted(INTAKE_LEFT_REVERSED);
            intakeRight.setInverted(INTAKE_RIGHT_REVERSED);
            intakeLeft.setRunMode(Motor.RunMode.RawPower);
            intakeRight.setRunMode(Motor.RunMode.RawPower);

            latchServo = new ServoEx(map, LATCH);
            descorerServo = new ServoEx(map, DESCORER);
            descorerServo.setInverted(DESCORER_REVERSED);

            drive = new MecanumDrive(map, pose);
            shooter = new Shooter();
            intake = new Intake();
            descorer = new Descorer();
        }

         */
        // SolversLib runs subsystem periodic methods in registration order.
        // Register the turret after the drive so tracking uses this loop's pose.

        reset();
        return inst;
    }





    public void endLoop() {
        // Clear before any scheduler subsystem reads; subsystem iteration order is unspecified.
        hubs.clearCache();
        /*if (!turretTuningOnly) {
            flightRecorder.addData("Alliance", alliance.toString());
            lastMeasuredVoltage = batterySensor.getVoltage();
            flightRecorder.addData("Battery (V)", lastMeasuredVoltage);
            double safeVoltage = Math.max(lastMeasuredVoltage, MIN_FEEDFORWARD_VOLTAGE);
            batteryFilter.updateValue(IDEAL_VOLTAGE / safeVoltage);
        }

         */

        CommandScheduler.getInstance().run();
        flightRecorder.addLine("<b>Loop timing</b>");
        double loopSeconds = hubs.getDeltaTime();
        if (loopSeconds > 0) {
            flightRecorder.addData("Loop rate (Hz)", 1.0 / loopSeconds);
        }



    }
}