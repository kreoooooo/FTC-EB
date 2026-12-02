package org.firstinspires.ftc.teamcode;



import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.OctoQuadConfig;
import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;
import com.qualcomm.robotcore.hardware.DcMotorSimple;


import org.firstinspires.ftc.teamcode.utilities.PIDController;
import org.firstinspires.ftc.teamcode.utilities.SimpleMotorFeedforward;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * Edit robot hardware, mechanism tuning, aiming, and Pedro configuration here.
 * PID/feedforward values remain zero until calibrated. Modes, targets and telemetry stay in subsystems.
 * Mechanism tuning groups are exposed in FTC Dashboard. Reinitialize after hardware or Pedro config edits.
 */
public final class RobotConstants {
    private RobotConstants() {}

    @Config
    public static class Hardware {
        public static String SHOOTER = "shooter";





        public static String INTAKE = "intake";

        public static String leftRamp = "ramp1";
        public static String rightRamp = "ramp2";
        public static boolean SHOOTER_REVERSED = true;




        public static boolean INTAKE_REVERSED = true;
        public static boolean RAMP_REVERSED = true;
    }

    @Config
    public static class IntakeTuning {
        public static double SLOW_INGEST_MULTIPLIER = 0.4;

        public static double IN_MOTOR_SPEED = 1.0;
        public static double OUT_MOTOR_SPEED = -1.0;
        public static double RAMP_LEFT_DOWN_POS = 1.0;
        public static double RAMP_RIGHT_DOWN_POS = 1.0;
        public static double RAMP_LEFT_POLLEN_POS = 1.0;
    }

    @Config
    public static class RampPos {
        public static double POLLENPOS = -0.25;
        public static double DOWNPOS = -1;
        public static double UPPOS = 0;
    }



    @Config
    public static class TeleOpTuning {
        public static double DRIVE_SPEED = 1.0;
        public static double TURN_SPEED = 0.7;
        // Starting values carried from DECODE; tune for this drivetrain.
        public static double HEADING_LOCK_TARGET_DEG = 165.0;
        public static double HEADING_kP = 0.7;
        public static double HEADING_kI = 0.0;
        public static double HEADING_kD = 0.07;
        // Field coordinates, in inches and degrees, used when USE_LAST_POSE is false.
        public static boolean USE_LAST_POSE = true;
        public static double START_X = 0.0;
        public static double START_Y = 0.0;
        public static double START_HEADING_DEG = 0.0;
    }

    @Config
    public static class ShooterTuning {
        PIDController pidc = new PIDController(0, 0, 0);
        SimpleMotorFeedforward ff = new SimpleMotorFeedforward(0, 0, 0);

        public double kP = 0.007;
        public double kI = 0.0;
        public double kD = 0.0;
        public double kS = 0.00;
        public double kV = 0.000;
        public double kA = 0.0;
        public double RPM = 0.0;

        public static int TICKS_PER_REV = 28;
        public static double VEL_SCALE = 1.;
        public static double TARGET_RPM = 1700.;

        public void setPID() {
            pidc.setPID(kP, kI, kD);
        }
        public void setFF() {
            ff.setKs(kS);
            ff.setKv(kV);
            ff.setKa(kA);
        }

        public void setRPM() {
            double TARGET_VEL = RPM * TICKS_PER_REV * VEL_SCALE / 60;
            pidc.setSetpoint(TARGET_VEL);
            double feedback = pidc.calculate(robot.get().shooterMotor.getVelocity());
            double feedfw = ff.calculate(TARGET_VEL);
            robot.get().shooterMotor.setVelocity(pidc.clamp(feedfw+feedback,-1.,1.));
        }
        public double[] getVels() {
            double[] vals = {0.,0.,0.,0.};
            vals[0] = robot.get().shooterMotor.getVelocity();
            vals[2] = robot.get().shooterMotor.getCurrent(CurrentUnit.AMPS);
            return vals;
        }
        public double[] getOuts() {
            double[] vals = {0.,0.,0.,0.};
            double TARGET_VEL = RPM * TICKS_PER_REV * VEL_SCALE / 60;
            pidc.setSetpoint(TARGET_VEL);
            vals[0] = pidc.calculate(robot.get().shooterMotor.getVelocity());
            vals[1] = ff.calculate(TARGET_VEL);
            vals[2] = vals[0]+vals[1];
            vals[3] = TARGET_VEL;
            return vals;
        }
    }










}
