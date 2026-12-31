package frc.robot.sharks.simulation;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.sharks.Constants;
import java.util.Comparator;
import java.util.List;
import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.drivesims.COTS;
import org.ironmaple.simulation.drivesims.SwerveDriveSimulation;
import org.ironmaple.simulation.drivesims.configs.DriveTrainSimulationConfig;
import org.ironmaple.simulation.drivesims.configs.SwerveModuleSimulationConfig;
import org.ironmaple.simulation.gamepieces.GamePieceOnFieldSimulation;
import org.ironmaple.simulation.seasonspecific.rebuilt2026.Arena2026Rebuilt;
import org.ironmaple.simulation.seasonspecific.rebuilt2026.RebuiltFuelOnField;

/**
 * Owns the only physical world in SIM. The drivetrain, gyro, fuel and simulated cameras
 * all refer to the same arena. No method in this class is used on the roboRIO or in replay.
 */
public final class MapleSimulationWorld {
  // MapleSim integrates the highly geared steering motor using explicit time steps.
  // A 5 ms physics step is unstable for the minimum steering inertia; use 0.5 ms,
  // while publishing only four evenly spaced sensor samples per 20 ms robot loop.
  public static final int SUBSTEPS = 40;
  public static final int ODOMETRY_SAMPLES = 4;
  public static final double PERIOD_S = Constants.Swerve.PERIODO_CONTROLE_SEGUNDOS;
  public static final double SUBSTEP_S = PERIOD_S / SUBSTEPS;
  // Approximate square bumper envelope from the existing 20.4 kg / 2.491 kg*m² model.
  // Replace with measured outside bumper dimensions when the 2027 chassis is available.
  public static final double BUMPER_SIZE_M = Math.sqrt(
      6 * Constants.Swerve.MOMENTO_INERCIA_ESTIMADO_KG_M2 / Constants.Swerve.MASSA_COM_BATERIA_E_BUMPERS_KG);
  public static final Pose2d START_POSE = new Pose2d(2, 4, Rotation2d.kZero);
  private final MapleOdometryClock clock = new MapleOdometryClock(ODOMETRY_SAMPLES, PERIOD_S);
  private final SimulatedArena arena;
  private final SwerveDriveSimulation drivetrain;
  private GamePieceOnFieldSimulation trainingTarget;
  private long resetRevision;
  private String scene = "Training";

  public MapleSimulationWorld(Translation2d[] moduleTranslations) {
    // MapleSim divides the supplied ROBOT period by the number of substeps. Set this
    // before constructing any module/gyro, because their history buffers use this count.
    SimulatedArena.overrideSimulationTimings(Seconds.of(PERIOD_S), SUBSTEPS);
    arena = new Arena2026Rebuilt();
    SimulatedArena.overrideInstance(arena);
    var config = DriveTrainSimulationConfig.Default()
        .withRobotMass(Kilograms.of(Constants.Swerve.MASSA_COM_BATERIA_E_BUMPERS_KG))
        .withBumperSize(Meters.of(BUMPER_SIZE_M), Meters.of(BUMPER_SIZE_M))
        .withCustomModuleTranslations(moduleTranslations.clone())
        .withGyro(COTS.ofPigeon2())
        .withSwerveModules(
            moduleConfig(Constants.Swerve.FRONT_LEFT), moduleConfig(Constants.Swerve.FRONT_RIGHT),
            moduleConfig(Constants.Swerve.BACK_LEFT), moduleConfig(Constants.Swerve.BACK_RIGHT));
    drivetrain = new SwerveDriveSimulation(config, START_POSE);
    arena.addDriveTrainSimulation(drivetrain);
    resetTrainingFuel();
  }

  /** Uses the same mechanical reductions and loaded wheel radius as the real IO. */
  private static SwerveModuleSimulationConfig moduleConfig(
      SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> c) {
    return new SwerveModuleSimulationConfig(
        DCMotor.getKrakenX60Foc(1), DCMotor.getKrakenX60Foc(1),
        c.DriveMotorGearRatio, c.SteerMotorGearRatio,
        Volts.of(c.DriveFrictionVoltage), Volts.of(c.SteerFrictionVoltage),
        Meters.of(c.WheelRadius),
        // MapleSim 0.4.0-beta requires >= 0.005 kg*m² for this output-side model.
        // Do not change the hardware estimate merely to satisfy the simulation bounds.
        KilogramSquareMeters.of(Math.max(0.005, c.SteerInertia)),
        Constants.Autonomo.COEFICIENTE_ATRITO_RODA);
  }

  public SwerveDriveSimulation drivetrain() { return drivetrain; }
  public Pose2d pose() { return drivetrain.getSimulatedDriveTrainPose(); }
  public double[] odometryTimestamps() { return clock.timestamps(); }
  /** Index of the final physics sample in each 5 ms odometry interval. */
  public static int odometrySampleIndex(int sample) {
    return (sample + 1) * (SUBSTEPS / ODOMETRY_SAMPLES) - 1;
  }

  public double frameTimestamp() { return clock.latestTimestamp(); }
  public long resetRevision() { return resetRevision; }
  public String scene() { return scene; }

  /** Called exactly once in Robot.simulationPeriodic; never from a ModuleIO. */
  public void advance() {
    boolean externalFieldReset = SimulatedArena.resetFieldSubscriber.get();
    arena.simulationPeriodic();
    clock.recordStep(Timer.getFPGATimestamp());
    if (externalFieldReset) {
      trainingTarget = null;
      resetRevision++;
      scene = "REBUILT 2026";
    }
  }

  /** Deliberate start/reset, not a correction from vision. Gyro stays continuous for the estimator. */
  public void resetRobot(Pose2d pose) {
    drivetrain.setSimulationWorldPose(pose);
    drivetrain.setRobotSpeeds(new ChassisSpeeds());
    clock.clearBatch();
    resetRevision++;
  }

  private GamePieceOnFieldSimulation addFuel(double x, double y) {
    var fuel = new RebuiltFuelOnField(new Translation2d(x, y));
    arena.addGamePiece(fuel);
    return fuel;
  }

  /** Sparse physical fuel scene for PS5 practice and the TrackingFuel path. */
  public void resetTrainingFuel() {
    resetRevision++;
    arena.clearGamePieces();
    trainingTarget = addFuel(3.6, 4);
    addFuel(2, 2.4);
    addFuel(3.1, 7.15);
    addFuel(7.9, 2.3);
    addFuel(9.2, 6.1);
    addFuel(14, 1.5);
    scene = "Training";
  }

  /** Controlled A/B experiment: only the first fuel is visible at the initial heading. */
  public void resetSglExerciseFuel() {
    resetRevision++;
    arena.clearGamePieces();
    trainingTarget = addFuel(3.6, 4);
    addFuel(3.1, 2.7); // outside initial FOV; a short clockwise sweep can reacquire it
    scene = "SGL exercise";
  }

  /** Official 2026 placement in MapleSim efficiency mode (not every fuel is spawned). */
  public void resetCompetitionFuel() {
    resetRevision++;
    arena.resetFieldForAuto();
    trainingTarget = null;
    scene = "REBUILT 2026";
  }

  /** Grounded fuel only: no projectiles or decorative inventory in the hubs/outposts. */
  public List<GamePieceOnFieldSimulation> groundedFuel() {
    return arena.gamePiecesOnField().stream()
        .filter(p -> "Fuel".equals(p.getType()))
        .sorted(Comparator.comparingDouble((GamePieceOnFieldSimulation p) -> p.getPoseOnField().getX())
            .thenComparingDouble(p -> p.getPoseOnField().getY()))
        .toList();
  }

  public List<Pose2d> fuelPoses() {
    return groundedFuel().stream().map(GamePieceOnFieldSimulation::getPoseOnField).toList();
  }

  /** Simulates another robot taking the known piece; remove the actual body, not a camera marker. */
  public void removeTrainingTarget() {
    if (!"REBUILT 2026".equals(scene)) {
      if (trainingTarget != null) arena.removeGamePiece(trainingTarget);
      trainingTarget = null;
    } else {
      groundedFuel().stream().min(Comparator.comparingDouble(
          p -> p.getPoseOnField().getTranslation().getDistance(pose().getTranslation())))
          .ifPresent(arena::removeGamePiece);
    }
  }
}
