package org.firstinspires.ftc.teamcode;





import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.seattlesolvers.solverslib.hardware.RevIMU;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystem.Intake;
import org.firstinspires.ftc.teamcode.subsystem.Ramp;
//import org.firstinspires.ftc.teamcode.subsystem.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystem.Shooter;
import com.seattlesolvers.solverslib.drivebase.MecanumDrive;

import java.util.List;


public class robot {
    private static robot inst;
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
    public Telemetry telemetry;
    public MecanumDrive drive;
    public MotorEx intakeMotor;
    public MotorEx kickerMotor;
    public MotorEx shooterMotor;

    public ServoEx rampLeft;
    public ServoEx rampRight;
    // for writing logs
    public MultipleTelemetry flightRecorder;

    public RevIMU imu;
    public GoBildaPinpointDriver pinpointDriver;

    public robot(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;

        shooterMotor = new MotorEx(hardwareMap, "shooter"); // left side expansion hub //port 2
        intakeMotor = new MotorEx(hardwareMap, "intake"); // right side control hub //port 2
        kickerMotor = new MotorEx(hardwareMap, "kicker"); // right side control hub //port 3
        rampLeft = new ServoEx(hardwareMap, "rampLeft"); // left //port 0
        rampRight = new ServoEx(hardwareMap, "rampRight"); // right //port 0

        pinpointDriver = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint"); // ExpHub I2C 1

        Motor fl, fr, bl, br;
        fl = new MotorEx(hardwareMap, "frontLeft"); //port 0
        fr = new MotorEx(hardwareMap, "frontRight"); //port 0
        bl = new MotorEx(hardwareMap, "backLeft");  //port 1
        br = new MotorEx(hardwareMap, "backRight"); //port 1

        //drive = new DifferentialDrive(fl, fr, bl, br);
        drive = new MecanumDrive(fl, fr, bl, br);

        imu = new RevIMU(hardwareMap);
        imu.init();
    }
    public static robot get() {
        return inst;
    }
}
