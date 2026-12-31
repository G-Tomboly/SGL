package frc.robot.sharks.simulation;

import static edu.wpi.first.units.Units.Seconds;
import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import frc.robot.sharks.sgl.GamepieceIO.GamepieceIOInputs;
import frc.robot.sharks.sgl.GamepieceIOSim;
import frc.robot.sharks.subsystems.swerve.Drive;
import org.ironmaple.simulation.SimulatedArena;
import org.junit.jupiter.api.Test;

/** Native HAL + MapleSim integration, run by Gradle CI. No GUI or real robot is required. */
class MapleSimulationSmokeTest {
  @Test void physicalDriveGyroOdometryAndFuelCameraShareOneWorld() {
    assertTrue(HAL.initialize(500, 0));
    SimHooks.pauseTiming();
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setAutonomous(false);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    try {
      assertTrue(DriverStation.isTeleopEnabled());
      Drive drive = Drive.criarSwerve();
      var world = drive.getSimulationWorld();
      assertEquals(40, SimulatedArena.getSimulationSubTicksIn1Period());
      assertEquals(.0005, SimulatedArena.getSimulationDt().in(Seconds), 1e-9);
      assertEquals(9, MapleSimulationWorld.odometrySampleIndex(0));
      assertEquals(39, MapleSimulationWorld.odometrySampleIndex(3));
      assertEquals(MapleSimulationWorld.START_POSE, drive.getPose());
      drive.periodic();
      try (var centers = NetworkTableInstance.getDefault()
               .getStructArrayTopic("/Inserir/2D/Fuels/Centros", Pose2d.struct)
               .subscribe(new Pose2d[0])) {
        assertEquals(6, centers.get().length, "live Fuel centers are advertised from the first periodic cycle");
      }

      Pose2d start = world.pose();
      for (int i = 0; i < 50; i++) cycle(drive, new ChassisSpeeds(.8, 0, 0));
      drive.periodic();
      assertTrue(world.pose().getX() - start.getX() > .15, "voltage-driven physical chassis translates");
      assertTrue(drive.getPose().getX() > start.getX() + .1, "wheel odometry follows the chassis");
      assertEquals(4, world.odometryTimestamps().length);
      assertTrue(drive.getPoseAtTimestamp(world.frameTimestamp()).isPresent());

      drive.setPose(MapleSimulationWorld.START_POSE);
      assertEquals(0, world.odometryTimestamps().length, "discard pre-reset samples");
      for (int i = 0; i < 65; i++) cycle(drive, new ChassisSpeeds(0, 0, -1));
      drive.periodic();
      assertTrue(world.pose().getRotation().getRadians() < -.25,
          () -> "clockwise chassis rotation; actual=" + world.pose()
              + ", measured=" + drive.getPose()
              + ", module states=" + java.util.Arrays.toString(java.util.Arrays.stream(world.drivetrain().getModules()).map(m -> m.getCurrentState()).toArray()));
      assertTrue(drive.getHeading().getRadians() < -.2, "simulated gyro follows physical rotation");
      assertTrue(Math.abs(drive.getHeading().minus(world.pose().getRotation()).getRadians()) < .35,
          "estimator and noisy gyro remain reasonably close");

      Pose2d physicalPose = world.pose();
      drive.relocalizeFromVision(new Pose2d(physicalPose.getX() + .1, physicalPose.getY(),
          physicalPose.getRotation()));
      assertEquals(physicalPose, world.pose(), "vision must never teleport the physics body");

      drive.setPose(MapleSimulationWorld.START_POSE);
      world.resetSglExerciseFuel();
      var detector = new GamepieceIOSim(world);
      var inputs = new GamepieceIOInputs();
      for (int i = 0; i < 14; i++) cameraCycle(drive, detector, inputs);
      assertEquals(2, world.fuelPoses().size());
      assertEquals(3, inputs.detections.length, "one visible physical fuel");
      world.removeTrainingTarget();
      for (int i = 0; i < 14; i++) cameraCycle(drive, detector, inputs);
      assertEquals(1, world.fuelPoses().size(), "remove actual body from MapleSim");
      try (var centers = NetworkTableInstance.getDefault()
               .getStructArrayTopic("/Inserir/2D/Fuels/Centros", Pose2d.struct)
               .subscribe(new Pose2d[0]);
           var removed = NetworkTableInstance.getDefault()
               .getStructArrayTopic("/Inserir/2D/Fuels/Circulos/002", Pose2d.struct)
               .subscribe(new Pose2d[0])) {
        assertEquals(1, centers.get().length, "dashboard tracks physical removal");
        assertEquals(0, removed.get().length, "unused circle slot is empty");
      }
      assertEquals(0, inputs.detections.length, "detector does not report removed fuel");
    } finally {
      DriverStationSim.setEnabled(false);
      DriverStationSim.notifyNewData();
      SimHooks.resumeTiming();
    }
  }

  private static void cycle(Drive drive, ChassisSpeeds request) {
    drive.periodic();
    drive.runVelocity(request);
    SimHooks.stepTiming(.02);
    drive.advanceSimulation();
  }

  private static void cameraCycle(Drive drive, GamepieceIOSim detector, GamepieceIOInputs inputs) {
    drive.periodic();
    detector.updateInputs(inputs);
    drive.stopImmediately();
    SimHooks.stepTiming(.02);
    drive.advanceSimulation();
  }
}
