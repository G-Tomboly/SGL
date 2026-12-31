package frc.robot.sharks.telemetry;

import static org.junit.jupiter.api.Assertions.*;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.networktables.NetworkTableInstance;
import java.util.List;
import org.junit.jupiter.api.Test;

/** Exercise the actual native NetworkTables publisher, not just generated geometry. */
class AdvantageScopeNetworkTest {
  @Test void directTopicsHaveTheExpectedTypesAndClearWhenPiecesDisappear() {
    assertTrue(HAL.initialize(500, 0));
    try (var nt = NetworkTableInstance.create();
         var view = new AdvantageScopeView(nt);
         var centers = nt.getStructArrayTopic("/Inserir/2D/Fuels/Centros", Pose2d.struct)
             .subscribe(new Pose2d[0]);
         var first = nt.getStructArrayTopic("/Inserir/2D/Fuels/Circulos/001", Pose2d.struct)
             .subscribe(new Pose2d[0]);
         var sixth = nt.getStructArrayTopic("/Inserir/2D/Fuels/Circulos/006", Pose2d.struct)
             .subscribe(new Pose2d[0]);
         var count = nt.getDoubleTopic("/Inserir/Graficos/Simulacao/QuantidadeFuels").subscribe(-1);
         var status = nt.getStringTopic("/Inserir/Status/Publicacao").subscribe("")) {
      var robot = new Pose2d(2, 4, Rotation2d.kZero);
      var pieces = List.of(new Pose2d(3, 4, Rotation2d.kZero),
          new Pose2d(4, 4, Rotation2d.kZero));
      view.publishDrive(robot, new ChassisSpeeds(), List.of(), List.of());
      view.publishPhysics(robot, robot, pieces, "Training", 1);
      assertEquals("Sharks 2027 - NT direto", status.get());
      assertEquals(2, count.get());
      assertArrayEquals(pieces.toArray(Pose2d[]::new), centers.get());
      assertEquals(17, first.get().length);
      assertTrue(sixth.getTopic().exists(), "empty slots must still be advertised");
      assertEquals(0, sixth.get().length);
      assertEquals("struct:Pose2d[]", first.getTopic().getTypeString());

      view.publishPhysics(robot, robot, List.of(), "Training", 1.02);
      assertEquals(0, count.get());
      assertEquals(0, centers.get().length);
      assertEquals(0, first.get().length);
      assertTrue(first.getTopic().exists(), "removed Fuel must clear, not disappear as a topic");
    }
  }
}
