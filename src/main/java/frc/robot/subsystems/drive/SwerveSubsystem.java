package frc.robot.subsystems.drive;

import static edu.wpi.first.units.Units.*;

import java.util.ArrayList;
import java.util.Optional;

import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.trajectory.PathPlannerTrajectoryState;
import com.pathplanner.lib.util.DriveFeedforwards;

import choreo.trajectory.SwerveSample;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.util.constants.DriveConstants;
import frc.robot.util.constants.LimelightConstants;
import frc.robot.util.constants.MetaConstants;
import frc.robot.util.constants.RobotConstants;
import frc.robot.util.limelight.LimelightHelpers;
import frc.robot.util.limelight.LimelightHelpers.PoseEstimate;
import frc.robot.util.constants.ChoreoConstants;
import frc.robot.RobotContainer;
import frc.robot.subsystems.limelight.Reading;
import static frc.robot.util.limelight.LimelightHelpers.PoseEstimate;
import swervelib.SwerveDrive;
import swervelib.SwerveDriveTest;
import swervelib.encoders.CANCoderSwerve;
import swervelib.imu.Pigeon2Swerve;
import swervelib.math.SwerveMath;
import swervelib.motors.TalonFXSwerve;
import swervelib.parser.PIDFConfig;
import swervelib.parser.SwerveControllerConfiguration;
import swervelib.parser.SwerveDriveConfiguration;
import swervelib.parser.SwerveModuleConfiguration;
import swervelib.parser.SwerveModulePhysicalCharacteristics;
import swervelib.parser.json.modules.AngleConversionFactorsJson;
import swervelib.parser.json.modules.ConversionFactorsJson;
import swervelib.parser.json.modules.DriveConversionFactorsJson;
import swervelib.telemetry.SwerveDriveTelemetry;
import swervelib.telemetry.SwerveDriveTelemetry.TelemetryVerbosity;
import gg.questnav.questnav.QuestNav;
import gg.questnav.questnav.PoseFrame;
import frc.robot.util.constants.DriveConstants.Quest;


public class SwerveSubsystem extends SubsystemBase {

    public static class AutonomousController 
            extends PPHolonomicDriveController
    {
        private static StructPublisher<Pose2d> autoPosePublisher = NetworkTableInstance
            .getDefault()
            .getStructTopic("Auto target pose", Pose2d.struct).publish();

        public AutonomousController() {
            super(
                new PIDConstants(
                    ChoreoConstants.PID.Translation.P,
                    ChoreoConstants.PID.Translation.I,
                    ChoreoConstants.PID.Translation.D
                ),
                new PIDConstants(
                    ChoreoConstants.PID.Heading.P,
                    ChoreoConstants.PID.Heading.I,
                    ChoreoConstants.PID.Heading.D
                )
            );
        }

        @Override
        public ChassisSpeeds calculateRobotRelativeSpeeds(
            Pose2d pose,
            PathPlannerTrajectoryState target
        ) {
            ChassisSpeeds speeds = super.calculateRobotRelativeSpeeds(pose,target);

            SmartDashboard.putNumber(
                "Auto/x",
                target.pose.getX()
            );
            SmartDashboard.putNumber(
                "Auto/y",
                target.pose.getY()
            );
            SmartDashboard.putNumber(
                "Auto/vx",
                target.fieldSpeeds.vxMetersPerSecond
            );
            SmartDashboard.putNumber(
                "Auto/vy",
                target.fieldSpeeds.vyMetersPerSecond
            );
            SmartDashboard.putNumber(
                "Auto/heading",
                target.heading.getRotations()
            );
            SmartDashboard.putNumber(
                "Auto/omega",
                target.fieldSpeeds.omegaRadiansPerSecond
            );
            autoPosePublisher.set(
                target.pose
            );

            return speeds;
        }
    }
    
    private final SwerveDrive swerveDrive;

    StructPublisher<Pose2d> posePublisher = NetworkTableInstance.getDefault()
            .getStructTopic("Odometry Pose", Pose2d.struct).publish();
    

    private final SendableChooser<SwerveGearing> gearChooser;

    enum SwerveGearing {
        LIGHT(7.03f),
        RIDICULUS(6.03f),
        LUDICRUS(5.27f);

        public final float gearRatio;

        private SwerveGearing(float gearRatio) {
            this.gearRatio = gearRatio;
        }
    }

    private final QuestNav questNav = new QuestNav();

    // Quest offset from Robot Center
    // X: Forward | Y: Left | Z: Up
    private static final Transform3d ROBOT_TO_QUEST = 
        new Transform3d(
            Quest.X.in(Meters),
            Quest.Y.in(Meters), 
            Quest.Z.in(Meters), 
            new Rotation3d()
        );

    public SwerveSubsystem() {
        // instantiate yagsl library classes
        SwerveDriveTelemetry.verbosity = TelemetryVerbosity.HIGH;

        try {
            // one liner >:3
            ConversionFactorsJson conversionFactors =
                new ConversionFactorsJson(){{
                    angle = new AngleConversionFactorsJson() {{
                        gearRatio = DriveConstants.Modules.Gearing.ANGLE;
                        calculate();
                    }};

                    drive = new DriveConversionFactorsJson() {{
                        gearRatio = DriveConstants.Modules.Gearing.Drive
                            .RIDICULUS;
                        diameter = DriveConstants.Modules.WHEEL_DIAMETER
                            .in(Inches);
                        calculate();
                    }};
                }};

            PIDFConfig drivePID = new PIDFConfig(
                    DriveConstants.Modules.PID.Drive.P,
                    DriveConstants.Modules.PID.Drive.I,
                    DriveConstants.Modules.PID.Drive.D,
                    DriveConstants.Modules.PID.Drive.F,
                    DriveConstants.Modules.PID.Drive.IZ
                );
            PIDFConfig anglePID = new PIDFConfig(
                    DriveConstants.Modules.PID.Angle.P,
                    DriveConstants.Modules.PID.Angle.I,
                    DriveConstants.Modules.PID.Angle.D,
                    DriveConstants.Modules.PID.Angle.F,
                    DriveConstants.Modules.PID.Angle.IZ
                );

            SwerveModulePhysicalCharacteristics physicalCharacteristics =
                new SwerveModulePhysicalCharacteristics(
                        conversionFactors,
                        DriveConstants.Modules.WHEEL_FRICTION_COEFFICIENT,
                        DriveConstants.Modules.OPTIMAL_VOLTAGE.in(Volts),
                        (int) DriveConstants.Modules.DRIVE_CURRENT_LIMIT
                            .in(Amps),
                        (int) DriveConstants.Modules.STEER_CURRENT_LIMIT
                            .in(Amps),
                        DriveConstants.Modules.DRIVE_RAMP.in(Seconds),
                        DriveConstants.Modules.STEER_RAMP.in(Seconds),
                        DriveConstants.Modules.DRIVE_FRICTION_VOLTAGE.in(Volts),
                        DriveConstants.Modules.STEER_FRICTION_VOLTAGE.in(Volts),
                        RobotConstants.MOMENT_OF_INERTIA
                            .in(KilogramSquareMeters),
                        RobotConstants.TOTAL_MASS.in(Kilograms)
                );

            // WARNING: if these types of motors ever change, so will this 
            // configuration
            SwerveModuleConfiguration modules[] = {
                new SwerveModuleConfiguration(
                    new TalonFXSwerve(
                        RobotConstants.CANIDs.Drive.FL.DRIVE,
                        true,
                        DCMotor.getKrakenX60Foc(1)
                    ),
                    new TalonFXSwerve(
                        RobotConstants.CANIDs.Drive.FL.STEER,
                        false,
                        DCMotor.getKrakenX44Foc(1)
                    ),
                    conversionFactors,
                    new CANCoderSwerve(
                        RobotConstants.CANIDs.Drive.FL.ENCODER
                    ),
                    DriveConstants.Modules.Offsets.FL.ANGLE.in(Degrees),
                    DriveConstants.Modules.Offsets.FL.X.in(Meters),
                    DriveConstants.Modules.Offsets.FL.Y.in(Meters),
                    anglePID, drivePID, physicalCharacteristics,
                    DriveConstants.Modules.Offsets.FL.ENCODER_INVERTED,
                    DriveConstants.Modules.Offsets.FL.DRIVE_INVERTED,
                    DriveConstants.Modules.Offsets.FL.ANGLE_INVERTED,
                    "PORT_BOW",
                    // Cosine compensation should not be used for simulations
                    // since it causes discrepancies not seen in real life.
                    !RobotBase.isSimulation()
                ),
                new SwerveModuleConfiguration(
                    new TalonFXSwerve(
                        RobotConstants.CANIDs.Drive.FR.DRIVE,
                        true,
                        DCMotor.getKrakenX60Foc(1)
                    ),
                    new TalonFXSwerve(
                        RobotConstants.CANIDs.Drive.FR.STEER,
                        false,
                        DCMotor.getKrakenX44Foc(1)
                    ),
                    conversionFactors,
                    new CANCoderSwerve(
                        RobotConstants.CANIDs.Drive.FR.ENCODER
                    ),
                    DriveConstants.Modules.Offsets.FR.ANGLE.in(Degrees),
                    DriveConstants.Modules.Offsets.FR.X.in(Meters),
                    DriveConstants.Modules.Offsets.FR.Y.in(Meters),
                    anglePID, drivePID, physicalCharacteristics,
                    DriveConstants.Modules.Offsets.FR.ENCODER_INVERTED,
                    DriveConstants.Modules.Offsets.FR.DRIVE_INVERTED,
                    DriveConstants.Modules.Offsets.FR.ANGLE_INVERTED,
                    "STARBOARD_BOW",
                    !RobotBase.isSimulation()
                ),
                new SwerveModuleConfiguration(
                    new TalonFXSwerve(
                        RobotConstants.CANIDs.Drive.BL.DRIVE,
                        true,
                        DCMotor.getKrakenX60Foc(1)
                    ),
                    new TalonFXSwerve(
                        RobotConstants.CANIDs.Drive.BL.STEER,
                        false,
                        DCMotor.getKrakenX44Foc(1)
                    ),
                    conversionFactors,
                    new CANCoderSwerve(
                        RobotConstants.CANIDs.Drive.BL.ENCODER
                    ),
                    DriveConstants.Modules.Offsets.BL.ANGLE.in(Degrees),
                    DriveConstants.Modules.Offsets.BL.X.in(Meters),
                    DriveConstants.Modules.Offsets.BL.Y.in(Meters),
                    anglePID, drivePID, physicalCharacteristics,
                    DriveConstants.Modules.Offsets.BL.ENCODER_INVERTED,
                    DriveConstants.Modules.Offsets.BL.DRIVE_INVERTED,
                    DriveConstants.Modules.Offsets.BL.ANGLE_INVERTED,
                    "PORT_QUARTER",
                    !RobotBase.isSimulation()
                ),
                new SwerveModuleConfiguration(
                    new TalonFXSwerve(
                        RobotConstants.CANIDs.Drive.BR.DRIVE,
                        true,
                        DCMotor.getKrakenX60Foc(1)
                    ),
                    new TalonFXSwerve(
                        RobotConstants.CANIDs.Drive.BR.STEER,
                        false,
                        DCMotor.getKrakenX44Foc(1)
                    ),
                    conversionFactors,
                    new CANCoderSwerve(
                        RobotConstants.CANIDs.Drive.BR.ENCODER
                    ),
                    DriveConstants.Modules.Offsets.BR.ANGLE.in(Degrees),
                    DriveConstants.Modules.Offsets.BR.X.in(Meters),
                    DriveConstants.Modules.Offsets.BR.Y.in(Meters),
                    anglePID, drivePID, physicalCharacteristics,
                    DriveConstants.Modules.Offsets.BR.ENCODER_INVERTED,
                    DriveConstants.Modules.Offsets.BR.DRIVE_INVERTED,
                    DriveConstants.Modules.Offsets.BR.ANGLE_INVERTED,
                    "STARBOARD_QUARTER",
                    !RobotBase.isSimulation()
                )
            };
            
            SwerveDriveConfiguration driveConfiguration =
                new SwerveDriveConfiguration(
                    modules,
                    new Pigeon2Swerve(RobotConstants.CANIDs.Drive.IMU),
                    DriveConstants.IMU.INVERTED,
                    physicalCharacteristics
            );

            PIDFConfig headingPID = new PIDFConfig(
                    DriveConstants.Control.HeadingPID.P,
                    DriveConstants.Control.HeadingPID.I,
                    DriveConstants.Control.HeadingPID.D,
                    DriveConstants.Control.HeadingPID.F,
                    DriveConstants.Control.HeadingPID.IZ
                );

            SwerveControllerConfiguration controllerConfiguration =
                new SwerveControllerConfiguration(
                    driveConfiguration,
                    headingPID,
                    DriveConstants.Control.Deadband.HEADING,
                    DriveConstants.MAX_ROBOT_VELOCITY.in(MetersPerSecond)
            );

            swerveDrive = new SwerveDrive(
                    driveConfiguration,
                    controllerConfiguration,
                    DriveConstants.MAX_ROBOT_VELOCITY.in(MetersPerSecond),
                    new Pose2d()
            );
        } catch (Exception e) {
            throw new RuntimeException(e);
        }
        // Heading correction should only be used while controlling the robot
        // via angle.
        swerveDrive.setHeadingCorrection(false);
        // Compensates for heading drift due to spinny fast
        swerveDrive.setAngularVelocityCompensation(
                DriveConstants.Control.AngularCompensation.ENABLE_IN_TELEOP,
                DriveConstants.Control.AngularCompensation.ENABLE_IN_AUTO,
                DriveConstants.Control.AngularCompensation
                    .COMPENSATION_COEFFICIENT
        );
        // Enable if you want to resynchronize your absolute encoders and motor
        // encoders periodically when they are not moving.
        //
        // TODO: idk this seems find
        swerveDrive.setModuleEncoderAutoSynchronize(true, 1);

        // register gearshifter with smartdashboard
        gearChooser = new SendableChooser<>();

        gearChooser.addOption(
            SwerveGearing.LIGHT.toString(),
            SwerveGearing.LIGHT
        );
        gearChooser.setDefaultOption(
            SwerveGearing.RIDICULUS.toString(),
            SwerveGearing.RIDICULUS
        );
        gearChooser.addOption(
            SwerveGearing.LUDICRUS.toString(),
            SwerveGearing.LUDICRUS
        );

        gearChooser.onChange(gearing -> changeGearing(gearing));

        SmartDashboard.putData("swerve/Drive Gearing", gearChooser);

        // register sysId commands with smartdashboard
        SmartDashboard.putData("swerve/SysId Drive Motors", sysIdDriveCommand());  
        SmartDashboard.putData("swerve/SysId Angle Motors", sysIdAngleCommand());
        SmartDashboard.putData("swerve/field", swerveDrive.field);
    };

    @Override
    public void periodic() {
        // this should be called every loop
        // [see](https://yet-another-software-suite.github.io/YAGSL/javadocs/swervelib/SwerveDrive.html#updateOdometry())
        swerveDrive.updateOdometry();
        questNav.commandPeriodic();

        if (questNav.isConnected()) {
            for (PoseFrame frame : questNav.getAllUnreadPoseFrames()) {
                if (frame.isTracking()) {
                    Pose3d questRobotPose = frame.questPose3d()
                        .transformBy(ROBOT_TO_QUEST.inverse());

                    swerveDrive.addVisionMeasurement(
                        questRobotPose.toPose2d(),
                        frame.dataTimestamp(),
                        VecBuilder.fill(
                            0.02,
                            0.02,
                            0.035
                        )
                    );                  
                    SmartDashboard.putNumberArray(
                        "QuestNav/Tracking",
                        new double[] {
                            questRobotPose.getX(),
                            questRobotPose.getY(),
                            questRobotPose.getZ(),
                            questRobotPose.getRotation().getX(),
                            questRobotPose.getRotation().getY(),
                            questRobotPose.getRotation().getZ()
                        }
                    );
                }
                
                SmartDashboard.putBoolean(
                    "QuestNav/Tracking",
                    frame.isTracking()
                );
            }
        }

        SmartDashboard.putBoolean(
            "QuestNav/Connected", 
            questNav.isConnected()
        );


        // ArrayList<Reading> mt1Readings = RobotContainer.limelightSubsystem
        //     .getMT1Readings();
        // ArrayList<Reading> mt2Readings = RobotContainer.limelightSubsystem
        //     .getMT2Readings();

        // ArrayList<Reading> mt2Filtered = new ArrayList<>();

        // // VALIDATE MT2 READINGS
        // for (Reading reading : mt2Readings) {
        //     boolean added;

        //     // Add Timestamp Validation to Reject Old Poses
        //     double timestamp = reading.getEstimate().timestampSeconds;
        //     double now = Timer.getTimestamp();
        //     double age = now - timestamp;

        //     Optional<Pose2d> predictedPose = swerveDrive.swerveDrivePoseEstimator.sampleAt(timestamp);

        //     // Add Deviation Validation to Reject Poses that have Varied too Far
        //     boolean validPoseDeviation = false;

        //     if (predictedPose.isPresent()) {
        //         double poseError = predictedPose.get()
        //             .getTranslation()
        //             .getDistance(reading.getEstimate().pose.getTranslation());

        //         validPoseDeviation = poseError < 
        //             LimelightConstants.DEVIATION_VALIDATION_THRESHOLD.in(Meters);

        //         SmartDashboard.putNumber(
        //             "Odometry/" + reading.getLimelightId() + "/poseError",
        //             poseError
        //         );
        //     }

        //     boolean validTimestamp =
        //         Double.isFinite(timestamp)
        //         && Double.isFinite(age)
        //         && age >= 0
        //         && age < LimelightConstants.TIMESTAMP_VALIDATION_THRESHOLD.in(Seconds);

        //     //Reject Poses if they are outside the field boundaries.
        //     boolean validFieldPose = (
        //         0 < reading.getEstimate().pose.getX()
        //         && reading.getEstimate().pose.getX()
        //             < MetaConstants.Field.LENGTH.in(Meters)
        //         ) && (
        //         0 < reading.getEstimate().pose.getY()
        //         && reading.getEstimate().pose.getY()
        //             < MetaConstants.Field.WIDTH.in(Meters)
        //         );
          
        //     // Reject Poses if the robot is spinning too fast, 
        //     boolean validSpinSpeed = RobotContainer.swerveDriveSubsystem
        //             .getAngularVelocity()
        //             .abs(RadiansPerSecond) < (2 * Math.PI);

        //     if (
        //         reading.getEstimate().tagCount >= 2
        //         && validTimestamp
        //         && validPoseDeviation
        //         && validFieldPose
        //         && validSpinSpeed
        //     ) {
        //         mt2Filtered.add(reading);
        //         added = true;
        //     } else {
        //         added = false;
        //     }

        //     SmartDashboard.putBoolean(
        //         "Odometry/" + reading.getLimelightId() + "/added",
        //         added
        //     );
        //     SmartDashboard.putNumber(
        //         "Odometry/" + reading.getLimelightId() + "/timestampAge",
        //         age
        //     );
        //     SmartDashboard.putBoolean(
        //         "Odometry/" + reading.getLimelightId() + "/validTimestamp",
        //         validTimestamp
        //     );
        //     SmartDashboard.putBoolean(
        //         "Odometry/" + reading.getLimelightId() + "/validPoseDeviation",
        //         validPoseDeviation
        //     );
        //     SmartDashboard.putBoolean(
        //         "Odometry/" + reading.getLimelightId() + "/validFieldPose",
        //         validFieldPose
        //     );
        //     SmartDashboard.putBoolean(
        //         "Odometry/" + reading.getLimelightId() + "/validSpinSpeed",
        //         validSpinSpeed
        //     );
        // }

        // // ADD MT2 READINGS
        // if (mt2Filtered.size() > 0) {
        //     // average the readings to get dissonance
        //     Translation2d averaged = new Translation2d();
        //     for (Reading filtered : mt2Filtered) {
        //         averaged = averaged.plus(
        //             filtered.getEstimate()
        //                 .pose
        //                 .getTranslation()
        //         );
        //     }

        //     averaged = averaged.div(mt2Filtered.size());

        //     double xDissonance = 0.0;
        //     double yDissonance = 0.0;

        //     for (Reading filtered : mt2Filtered) {
        //         Translation2d translation = filtered.getEstimate().pose.getTranslation();

        //         xDissonance += Math.pow(
        //             translation.getX() - averaged.getX(), 2
        //         );

        //         yDissonance += Math.pow(
        //             translation.getY() - averaged.getY(), 2
        //         );
        //     }

        //     xDissonance = Math.max(xDissonance / mt2Filtered.size(), 0.024);
        //     yDissonance = Math.max(yDissonance / mt2Filtered.size(), 0.024);

        //     SmartDashboard.putNumber("Odometry/xDissonance", xDissonance);
        //     SmartDashboard.putNumber("Odometry/yDissonance", yDissonance);
            
        //     // Clamp TranslationDissonance to prevent over or underconfidence.
        //     double xTranslationDissonance = MathUtil.clamp(
        //         Math.pow(xDissonance / 0.04, 3),
        //         0.5,
        //         10.0
        //     );

        //     double yTranslationDissonance = MathUtil.clamp(
        //         Math.pow(yDissonance / 0.04, 3),
        //         0.5,
        //         10.0
        //     );

        //     for (Reading filtered: mt2Filtered) {
        //         PoseEstimate estimate = filtered.getEstimate();
        //         double[] stddevs = filtered.getStddevs();

        //         double questTrustScale = questNav.isTracking() ? 3.0 : 1.0;

        //         swerveDrive.addVisionMeasurement(
        //             estimate.pose,
        //             estimate.timestampSeconds,
        //             VecBuilder.fill(
        //                 stddevs[0] * xTranslationDissonance * questTrustScale,
        //                 stddevs[1] * yTranslationDissonance * questTrustScale,
        //                 999999 // stddevs[2] 
        //             )
        //         );

        //     }
        // }

        posePublisher.set(getPose());

        SmartDashboard.putNumber(
            "Swerve/Heading",
            getHeading().getRotations()
        );
        SmartDashboard.putNumber(
            "Swerve/angularVelocity",
            getAngularVelocity().in(RadiansPerSecond)
        );
        SmartDashboard.putNumber(
            "Swerve/velocity_x",
            getXVelocity().in(MetersPerSecond)
        );
        SmartDashboard.putNumber(
            "Swerve/velocity_y",
            getYVelocity().in(MetersPerSecond)
        );
    }

    public void snapToVision() {
        ArrayList<Reading> mt1Readings = RobotContainer.limelightSubsystem
            .getMT1Readings();
        
        for (Reading reading : mt1Readings) {
            PoseEstimate estimate = reading.getEstimate();
            if (
                estimate.tagCount > 0
                && RobotContainer.swerveDriveSubsystem.getAngularVelocity()
                    .lt(
                        RadiansPerSecond.of(Math.PI)
                    )
            ) {
                swerveDrive.addVisionMeasurement(
                    estimate.pose,
                    estimate.timestampSeconds,
                    VecBuilder.fill(
                        0.3,
                        0.3,
                        0.3
                    )
                );
            }
        }

        RobotContainer.limelightSubsystem.setIMUModes(1);
        RobotContainer.limelightSubsystem.updatePositions();
    }
    

    @Override
    public void simulationPeriodic() {}

    /**
     * drive field-oriented
     * @param translation field-oriented translation; m / s
     * @param rotation angular rate; rads / s
     */
    public void drive(Translation2d translation, double rotation) {
        swerveDrive.drive(
            translation,
            rotation,
            true,
            false
        );
    }

    /**
     * drive robot-oriented
     * @param speeds chassis speeds
     * @param feedforwards module feedforwards
     */
    public void driveRobotRelative(
        ChassisSpeeds speeds,
        DriveFeedforwards feedforwards
    ) {
        swerveDrive.drive(
            speeds,
            swerveDrive.toServeModuleStates(speeds, true),
            // TODO: make sure this is the right call
            feedforwards.linearForces()
        );
    }

    /**
     * drive robot-oriented
     * @param translation robot-oriented translation; m / s
     * @param rotation angular rate; rads / s
     */
    public void driveRobotRelative(
        Translation2d translation, 
        double rotation
    ) {
        swerveDrive.drive(
            translation,
            rotation,
            false,
            false
        );
    }

    public void resetOdometry(Pose2d pose) {
        RobotContainer.limelightSubsystem.setIMUModes(1);
        swerveDrive.resetOdometry(pose);
        questNav.setPose(new Pose3d(pose).transformBy(ROBOT_TO_QUEST));
        RobotContainer.limelightSubsystem.updatePositions();
    }

    public void resetOdometry() {
        resetOdometry(
            new Pose2d()
        );
    }
    public Pose2d getPose() {
        return swerveDrive.getPose();
    }

    public Pose3d get3dPose() {
        return new Pose3d(getPose());
    }
    
    public ChassisSpeeds getVelocity() {
        return swerveDrive.getFieldVelocity();
    }

    public ChassisSpeeds getRobotRelativeVelocity() {
        return swerveDrive.getRobotVelocity();
    }
    public LinearVelocity getXVelocity() {
        return MetersPerSecond.of(
                getVelocity().vxMetersPerSecond
            );
    }

    public LinearVelocity getYVelocity() {
        return MetersPerSecond.of(
                getVelocity().vyMetersPerSecond
            );
    }

    /*
     * angular velocity in radians per second
     */
    public AngularVelocity getAngularVelocity() {
        return RadiansPerSecond.of(
            getVelocity().omegaRadiansPerSecond
        );
    }

    public Rotation2d getRotation() {
        return getPose().getRotation();
    }

    public Rotation2d getHeading() {
        return swerveDrive.getOdometryHeading();
    }

    public void setMotorBrake(boolean isBraking) {
        swerveDrive.setMotorIdleMode(isBraking);
    }

    public void xStance() {
        swerveDrive.lockPose();
    }

    public Command sysIdDriveCommand() {
        return SwerveDriveTest.generateSysIdCommand(
                SwerveDriveTest.setDriveSysIdRoutine(
                    new SysIdRoutine.Config(), 
                    this,
                    swerveDrive, 
                    12.0, 
                    true
                ),
                10.0, // delay between each section of the command
                5.0, // how long to run each quasistatic section
                2.0 // how long to run each dynamic section
        );
    }

    public Command sysIdAngleCommand() {
        return SwerveDriveTest.generateSysIdCommand(
                SwerveDriveTest.setAngleSysIdRoutine(
                    new SysIdRoutine.Config(),
                    this,
                    swerveDrive
                ),
                10.0,
                5.0,
                2.0
        );
    }

    public void changeGearing(SwerveGearing gearing) {
        swerveDrive.setDriveMotorConversionFactor(
            SwerveMath.calculateMetersPerRotation(
                DriveConstants.Modules.WHEEL_DIAMETER.in(Meters)
                ,
                gearing.gearRatio
            )
        );
    }

    public Field2d getField() {
        return swerveDrive.field;
    }

    public void addVisionMeasurement(
        Pose2d pose,
        double timestamp,
        Matrix<N3, N1> standardDeviations
    ) {
        swerveDrive.addVisionMeasurement(pose, timestamp);
    }

    public double getDriveGearRatio() {
        return gearChooser.getSelected().gearRatio;
    }
}
