package frc.robot.sharks.subsystems.swerve.gyro;

import static edu.wpi.first.units.Units.RadiansPerSecond;

import frc.robot.sharks.simulation.MapleSimulationWorld;
import org.ironmaple.simulation.drivesims.GyroSimulation;

/** Simulated Pigeon 2, independent of wheel odometry and synchronized with MapleSim. */
public final class GyroIOSim implements GyroIO {
  private final GyroSimulation gyro;
  private final MapleSimulationWorld world;

  public GyroIOSim(MapleSimulationWorld world) {
    this.world = world;
    gyro = world.drivetrain().getGyroSimulation();
  }

  @Override
  public void updateInputs(GyroIOInputs inputs) {
    inputs.connected = true;
    inputs.yawPosition = gyro.getGyroReading();
    inputs.yawVelocityRadPerSec = gyro.getMeasuredAngularVelocity().in(RadiansPerSecond);
    // The arena is planar: it does not model pitch/roll over a ramp.
    inputs.pitchDegrees = 0;
    inputs.rollDegrees = 0;
    double[] timestamps = world.odometryTimestamps();
    var readings = gyro.getCachedGyroReadings();
    if (timestamps.length != MapleSimulationWorld.ODOMETRY_SAMPLES
        || readings.length != MapleSimulationWorld.SUBSTEPS) {
      inputs.odometryYawTimestamps = new double[0];
      inputs.odometryYawPositions = new edu.wpi.first.math.geometry.Rotation2d[0];
    } else {
      inputs.odometryYawTimestamps = timestamps;
      inputs.odometryYawPositions = new edu.wpi.first.math.geometry.Rotation2d[timestamps.length];
      for (int i = 0; i < timestamps.length; i++) {
        inputs.odometryYawPositions[i] = readings[MapleSimulationWorld.odometrySampleIndex(i)];
      }
    }
  }
}
