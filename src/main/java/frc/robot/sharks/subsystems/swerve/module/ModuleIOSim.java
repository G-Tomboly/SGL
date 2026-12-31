package frc.robot.sharks.subsystems.swerve.module;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import frc.robot.sharks.Constants;
import frc.robot.sharks.simulation.MapleSimulationWorld;
import org.ironmaple.simulation.drivesims.SwerveModuleSimulation;
import org.ironmaple.simulation.motorsims.SimulatedMotorController.GenericMotorController;

/**
 * MapleSim bridge for one physical swerve module. Requests from Module are in mechanism
 * coordinates; no real CANcoder offsets, inversion or rotor ratios are applied twice.
 * The closed loops run inside MapleSim at 0.5 ms; updateInputs only reads the latest sensors.
 */
public final class ModuleIOSim implements ModuleIO {
  private final MapleSimulationWorld world;
  private final SwerveModuleSimulation module;
  private final PIDController drivePid = new PIDController(0.05, 0, 0, MapleSimulationWorld.SUBSTEP_S);
  private final PIDController steerPid = new PIDController(8, 0, 0, MapleSimulationWorld.SUBSTEP_S);
  private final double modelKV;
  private double driveKS = 0.25, driveKV;
  private double targetVelocity, targetAngle, additionalFF;
  private double driveOpenVolts, steerOpenVolts;
  private boolean driveClosedLoop, steerClosedLoop;

  public ModuleIOSim(MapleSimulationWorld world, int moduleIndex) {
    this.world = world;
    module = world.drivetrain().getModules()[moduleIndex];
    var driveConfig = module.getDriveMotorConfigs();
    var steerConfig = module.getSteerMotorConfigs();
    modelKV = driveConfig.gearing / driveConfig.motor.KvRadPerSecPerVolt;
    driveKV = modelKV;
    steerPid.enableContinuousInput(-Math.PI, Math.PI);
    var driveLimit = new GenericMotorController(driveConfig.motor)
        .withCurrentLimit(Amps.of(Constants.Swerve.LIMITE_CORRENTE_TRACAO_AMPERES));
    var steerLimit = new GenericMotorController(steerConfig.motor)
        .withCurrentLimit(Amps.of(Constants.Swerve.LIMITE_CORRENTE_DIRECAO_AMPERES));

    // Both controller interfaces receive output-side and motor-side readings separately.
    // Limit the resulting motor voltage using MapleSim's stator-current model.
    module.useDriveMotorController((angle, speed, rotorAngle, rotorSpeed) -> {
      double volts = DriverStation.isDisabled() ? 0 : driveClosedLoop
          ? drivePid.calculate(speed.in(RadiansPerSecond), targetVelocity)
              + driveKS * Math.signum(targetVelocity) + driveKV * targetVelocity + additionalFF
          : driveOpenVolts;
      return driveLimit.constrainOutputVoltage(rotorAngle, rotorSpeed, Volts.of(safeVoltage(volts)));
    });
    module.useSteerMotorController((angle, speed, rotorAngle, rotorSpeed) -> {
      double volts = DriverStation.isDisabled() ? 0 : steerClosedLoop
          ? steerPid.calculate(MathUtil.angleModulus(angle.in(Radians)), targetAngle)
          : steerOpenVolts;
      return steerLimit.constrainOutputVoltage(rotorAngle, rotorSpeed, Volts.of(safeVoltage(volts)));
    });
  }

  private static double safeVoltage(double volts) {
    return Double.isFinite(volts) ? MathUtil.clamp(volts, -12, 12) : 0;
  }

  @Override
  public void updateInputs(ModuleIOInputs inputs) {
    inputs.driveConnected = true;
    inputs.drivePositionRad = module.getDriveWheelFinalPosition().in(Radians);
    inputs.rawDriveRotations = module.getDriveEncoderUnGearedPosition().in(Rotations);
    inputs.driveVelocityRadPerSec = module.getDriveWheelFinalSpeed().in(RadiansPerSecond);
    inputs.driveAppliedVolts = module.getDriveMotorAppliedVoltage().in(Volts);
    inputs.driveCurrentAmps = Math.abs(module.getDriveMotorStatorCurrent().in(Amps));

    inputs.turnConnected = true;
    inputs.turnEncoderConnected = true;
    inputs.rawTurnRotations = module.getSteerRelativeEncoderPosition().in(Rotations);
    inputs.turnAbsolutePosition = module.getSteerAbsoluteFacing();
    inputs.turnPosition = inputs.turnAbsolutePosition;
    inputs.turnVelocityRadPerSec = module.getSteerAbsoluteEncoderSpeed().in(RadiansPerSecond);
    inputs.turnAppliedVolts = module.getSteerMotorAppliedVoltage().in(Volts);
    inputs.turnCurrentAmps = Math.abs(module.getSteerMotorStatorCurrent().in(Amps));

    double[] timestamps = world.odometryTimestamps();
    var wheelPositions = module.getCachedDriveWheelFinalPositions();
    var steerPositions = module.getCachedSteerAbsolutePositions();
    if (timestamps.length != MapleSimulationWorld.ODOMETRY_SAMPLES
        || wheelPositions.length != MapleSimulationWorld.SUBSTEPS
        || steerPositions.length != MapleSimulationWorld.SUBSTEPS) {
      inputs.odometryTimestamps = new double[0];
      inputs.odometryDrivePositionsRad = new double[0];
      inputs.odometryTurnPositions = new Rotation2d[0];
      return;
    }
    inputs.odometryTimestamps = timestamps;
    inputs.odometryDrivePositionsRad = new double[timestamps.length];
    inputs.odometryTurnPositions = new Rotation2d[timestamps.length];
    for (int i = 0; i < timestamps.length; i++) {
      int sample = MapleSimulationWorld.odometrySampleIndex(i);
      inputs.odometryDrivePositionsRad[i] = wheelPositions[sample].in(Radians);
      inputs.odometryTurnPositions[i] = steerPositions[sample];
    }
  }

  @Override
  public void setDriveOpenLoop(double volts) {
    if (driveClosedLoop) drivePid.reset();
    driveClosedLoop = false;
    driveOpenVolts = safeVoltage(volts);
    additionalFF = 0;
  }

  @Override
  public void setTurnOpenLoop(double volts) {
    if (steerClosedLoop) steerPid.reset();
    steerClosedLoop = false;
    steerOpenVolts = safeVoltage(volts);
  }

  @Override
  public void setDriveVelocity(double velocityRadPerSec) {
    setDriveVelocity(velocityRadPerSec, 0);
  }

  @Override
  public void setDriveVelocity(double velocityRadPerSec, double feedforwardVolts) {
    if (!Double.isFinite(velocityRadPerSec) || !Double.isFinite(feedforwardVolts)) {
      setDriveOpenLoop(0);
      return;
    }
    if (!driveClosedLoop) drivePid.reset();
    driveClosedLoop = true;
    targetVelocity = velocityRadPerSec;
    additionalFF = feedforwardVolts;
  }

  @Override
  public void setTurnPosition(Rotation2d angle) {
    if (angle == null || !Double.isFinite(angle.getRadians())) {
      setTurnOpenLoop(0);
      return;
    }
    if (!steerClosedLoop) steerPid.reset();
    steerClosedLoop = true;
    targetAngle = angle.getRadians();
  }

  @Override
  public void setDriveGains(double kP, double kI, double kD, double kS, double kV, double kA) {
    drivePid.setPID(kP, kI, kD);
    driveKS = kS;
    driveKV = kV > 0 ? kV : modelKV;
    // Acceleration FF is already supplied by the drivetrain when enabled.
  }

  @Override
  public void setTurnGains(double kP, double kI, double kD, double kS, double kV, double kA) {
    steerPid.setPID(kP, kI, kD);
  }
}
