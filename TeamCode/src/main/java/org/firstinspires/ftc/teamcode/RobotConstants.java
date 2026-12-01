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
        public static double RAMP_RIGHT_POLLEN_POS = 0.5;
        public static double RAMP_LEFT_UP_POS = 1.0;
        public static double RAMP_RIGHT_UP_POS = 1.0;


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

        @Config
        public static class TurretTuning {
            // Enable to apply Dashboard PID/tolerance edits each loop.
            public static boolean tuning = false;
            public static double kS = 0;
            public static double kP = 0.0155000067;
            public static double kI = 0.0;
            public static double kD = 0.0003;
            public static double ANGULAR_VELOCITY_FEEDFORWARD = 0.0; // turret output per rad/s of robot rotation
            public static double GEAR_RATIO = 1; // encoder-shaft rotations per turret rotation
            public static double ENCODER_PPR = 4000.0;
            public static double TURRET_ENCODER_CPR = ENCODER_PPR * GEAR_RATIO; // Configure for the new encoder and gearing.
            public static double TURRET_MAX_ANGLE = 90; // deg
            public static double TURRET_PID_TOLERANCE = 0.0; //deg
            public static double TURRET_SAFE_ZONE = 170;
        }


    @Config
    public static class Aiming {
        public static double TURRET_OFFSET = -.59;
        public static double BLUE_UPPER_HIVE_X = 84.0;
        public static double BLUE_UPPER_HIVE_Y = 88.0;
        public static double FIELD_MIDLINE = 71.5;
    }

    @Config
    public static class Sensors {
        public static double MIN_FEEDFORWARD_VOLTAGE = 9.0;
        public static int BATTERY_FILTER_SAMPLES = 3;
        public static final double IDEAL_VOLTAGE = 12.5;
        public static double TURRET_ENCODER_OFFSET = 65.5555556; // Original offset plus 180 degrees, normalized.
        // Motor whose encoder socket receives the turret's quadrature cable.
        // This selects feedback only; turret motion is driven by the CR servo pair.
        // Change this independently to any configured motor name before initialization.
        public static String TURRET_QUADRATURE_MOTOR_NAME = "frontLeft";
    }

    public static class Pedro {
        // https://shop.swyftrobotics.com/products/swyft-linear-odometry-module
        // Official example: https://cdn.shopify.com/s/files/1/0875/8486/6598/files/swyft_encoder_gobilda_pinpoint_example_code.java?v=1764901678
        public static final double SWYFT_COUNTS_PER_REV = 4096.0;
        public static final double SWYFT_WHEEL_DIAMETER_MM = 38.0;
        public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
            c.frontLeftName.set("frontLeft");
            c.backLeftName.set("backLeft");
            c.frontRightName.set("frontRight");
            c.backRightName.set("backRight");

            c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
            c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
            c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
            c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);

            c.manualBrakeMode.set(false);
        });

        // Run the OctoQuad Custom-pod tuner; replace this block with its calibrated output.
        public static OctoQuadConfig localizerConfig = new OctoQuadConfig(c -> {
            c.name.set("octoquad");
            c.xPodPort.set(1);
            c.yPodPort.set(0);
            c.ticksPerUnit.set(863.0);
            c.xPodOffset.set(-3.0118110236220472);
            c.yPodOffset.set(-6.535433070866143);
            c.xPodDirection.set(OctoQuad.EncoderDirection.FORWARD);
            c.yPodDirection.set(OctoQuad.EncoderDirection.FORWARD);
            c.globalDistanceUnit.set(DistanceUnit.INCH);
            c.offsetUnits.set(DistanceUnit.INCH);
            c.i2cRecoveryMode.set(OctoQuad.I2cRecoveryMode.MODE_1_PERIPH_RST_ON_FRAME_ERR);
            c.headingScalar.set(1.0251925925074825);
        });


        public static ForesightConfig foresightConfig = new ForesightConfig(
                c -> {
                    Controller primaryTranslationalForward = Controller.proportional(0.8578487635687276);
                    Controller secondaryTranslationalForward = Controller.proportional(0.31695219599751917);
                    Controller primaryTranslationalLateral = Controller.proportional(3.8998092863708047);
                    Controller secondaryTranslationalLateral = Controller.proportional(1.4408753264907128);

                    c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                    c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                    c.coast.set(Controller.proportionalFeedforward(0.02351254238809543));
                    c.brake.set(Controller.proportionalFeedforward(0.019985661029881117));

                    c.headingFeedback.set(Controller.proportional(16.097172981232497));
                    c.headingBrakeCoefficients.set(Vector2D.cartesian(0.030934149835709503, 0.006769229206772925));

                    c.linearBrakeCoefficients.set(Matrix.diag(0.03497176983080196, 0.019992395296432694));
                    c.quadraticBrakeCoefficients.set(Matrix.diag(0.002140917581560157, 0.002255185682361066));

                    c.maxAchievableForwardVelocity.set(64.45037764281078);
                    c.maxAchievableStrafeVelocity.set(50.42337088596487);
                    c.naturalForwardDeceleration.set(83.78884252853261);
                    c.naturalStrafeDeceleration.set(108.30375940124887);
                }
        );

    }
}
