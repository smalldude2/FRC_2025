package frc.robot.util;

import static edu.wpi.first.units.Units.*;
import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.units.DistanceUnit;
import edu.wpi.first.units.measure.Distance;
import frc.robot.util.assembly.Assembly;
import frc.robot.util.assembly.Range;
import frc.robot.util.assembly.Zone;
import org.junit.jupiter.api.Test;

public class AssemblyTests {
  static class MockSubsystem {
    Distance setpoint;
    Distance position;
    Assembly<DistanceUnit> assembly =
        new Assembly<>("MockSubsystem", this::getPosition, this::updateSetpoint);

    private void updateSetpoint(Distance dist) {
      this.setpoint = dist;
    }

    private Distance getPosition() {
      return this.position;
    }
  }

  @Test
  void testZeroExclusionZone() {
    var parent = new MockSubsystem();
    var child = new MockSubsystem();

    child.assembly.withParent(parent.assembly).build();

    parent.position = Meters.of(1.0);

    // Test valid position
    child.assembly.updateSetpoint(Meters.of(0.5));
    child.assembly.periodic();
    assertEquals(child.setpoint.in(Meters), 0.5);

    // Test valid position
    child.assembly.updateSetpoint(Meters.of(-1.0));
    child.assembly.periodic();
    assertEquals(child.setpoint.in(Meters), -1.0);

    // Test valid position
    child.assembly.updateSetpoint(Meters.of(5.0));
    child.assembly.periodic();
    assertEquals(child.setpoint.in(Meters), 5.0);

    // Try a different parrent position
    parent.position = Meters.of(-3.0);

    // Test valid position
    child.assembly.updateSetpoint(Meters.of(0.5));
    child.assembly.periodic();
    assertEquals(child.setpoint.in(Meters), 0.5);

    // Test valid position
    child.assembly.updateSetpoint(Meters.of(-1.0));
    child.assembly.periodic();
    assertEquals(child.setpoint.in(Meters), -1.0);

    // Test valid position
    child.assembly.updateSetpoint(Meters.of(5.0));
    child.assembly.periodic();
    assertEquals(child.setpoint.in(Meters), 5.0);
  }

  @Test
  void testOneExclusionZone() {
    var parent = new MockSubsystem();
    var child = new MockSubsystem();

    child
        .assembly
        .withParent(parent.assembly)
        .addExclusionZone(Zone.of(Meters.of(0.0), Range.of(Meters.of(0.0), Meters.of(1.0))))
        .build();

    parent.position = Meters.of(1.0);

    // Test valid position
    child.assembly.updateSetpoint(Meters.of(0.5));
    child.assembly.periodic();
    assertEquals(child.setpoint.in(Meters), 0.5);

    // Test position below lower limit
    child.assembly.updateSetpoint(Meters.of(-1.0));
    child.assembly.periodic();
    assertEquals(child.setpoint.in(Meters), 0.0);

    // Test position above upper limit
    child.assembly.updateSetpoint(Meters.of(5.0));
    child.assembly.periodic();
    assertEquals(child.setpoint.in(Meters), 1.0);

    // Try a different parrent position
    parent.position = Meters.of(-3.0);

    // Test valid position
    child.assembly.updateSetpoint(Meters.of(0.5));
    child.assembly.periodic();
    assertEquals(child.setpoint.in(Meters), 0.5);

    // Test position below lower limit
    child.assembly.updateSetpoint(Meters.of(-1.0));
    child.assembly.periodic();
    assertEquals(child.setpoint.in(Meters), 0.0);

    // Test position above upper limit
    child.assembly.updateSetpoint(Meters.of(5.0));
    child.assembly.periodic();
    assertEquals(child.setpoint.in(Meters), 1.0);
  }

  @Test
  void testTwoExclusionZone() {
    var parent = new MockSubsystem();
    var child = new MockSubsystem();

    child
        .assembly
        .withParent(parent.assembly)
        .addExclusionZone(Zone.of(Meters.of(0.0), Range.of(Meters.of(0.0), Meters.of(1.0))))
        // at 0.5, it should be -0.5 -> 1.5
        .addExclusionZone(Zone.of(Meters.of(1.0), Range.of(Meters.of(-1.0), Meters.of(2.0))))
        .build();

    // Test before first exclusion zone
    parent.position = Meters.of(-1.0);

    // Test valid position
    child.assembly.updateSetpoint(Meters.of(0.5));
    child.assembly.periodic();
    assertEquals(child.setpoint.in(Meters), 0.5);

    // Test position below lower limit
    child.assembly.updateSetpoint(Meters.of(-1.0));
    child.assembly.periodic();
    assertEquals(child.setpoint.in(Meters), 0.0);

    // Test position above upper limit
    child.assembly.updateSetpoint(Meters.of(5.0));
    child.assembly.periodic();
    assertEquals(child.setpoint.in(Meters), 1.0);

    // Test between exclusion zones
    parent.position = Meters.of(0.5);

    // Test valid position
    child.assembly.updateSetpoint(Meters.of(0.5));
    child.assembly.periodic();
    assertEquals(child.setpoint.in(Meters), 0.5);

    // Test edge position
    child.assembly.updateSetpoint(Meters.of(1.5));
    child.assembly.periodic();
    assertEquals(child.setpoint.in(Meters), 1.5);

    // Test position below lower limit
    child.assembly.updateSetpoint(Meters.of(-2.0));
    child.assembly.periodic();
    assertEquals(child.setpoint.in(Meters), -0.5);

    // Test position above upper limit
    child.assembly.updateSetpoint(Meters.of(5.0));
    child.assembly.periodic();
    assertEquals(child.setpoint.in(Meters), 1.5);

    // Test after second exclusion zone
    parent.position = Meters.of(3.0);

    // Test valid position
    child.assembly.updateSetpoint(Meters.of(0.5));
    child.assembly.periodic();
    assertEquals(child.setpoint.in(Meters), 0.5);

    // Test valid position
    child.assembly.updateSetpoint(Meters.of(1.5));
    child.assembly.periodic();
    assertEquals(child.setpoint.in(Meters), 1.5);

    // Test position below lower limit
    child.assembly.updateSetpoint(Meters.of(-1.5));
    child.assembly.periodic();
    assertEquals(child.setpoint.in(Meters), -1.0);

    // Test position above upper limit
    child.assembly.updateSetpoint(Meters.of(5.0));
    child.assembly.periodic();
    assertEquals(child.setpoint.in(Meters), 2.0);
  }

  @Test
  void testThreeExclusionZone() {
    var parent = new MockSubsystem();
    var child = new MockSubsystem();

    child
        .assembly
        .withParent(parent.assembly)
        .addExclusionZone(Zone.of(Meters.of(0.0), Range.of(Meters.of(0.0), Meters.of(1.0))))
        // at 0.5, it should be -0.5 -> 1.5
        .addExclusionZone(Zone.of(Meters.of(1.0), Range.of(Meters.of(-1.0), Meters.of(2.0))))
        // at 2.0, it should be 0.0 -> 2.5
        .addExclusionZone(Zone.of(Meters.of(3.0), Range.of(Meters.of(1.0), Meters.of(3.0))))
        .build();

    // Test before first exclusion zone
    parent.position = Meters.of(-1.0);

    // Test valid position
    child.assembly.updateSetpoint(Meters.of(0.5));
    child.assembly.periodic();
    assertEquals(child.setpoint.in(Meters), 0.5);

    // Test position below lower limit
    child.assembly.updateSetpoint(Meters.of(-1.0));
    child.assembly.periodic();
    assertEquals(child.setpoint.in(Meters), 0.0);

    // Test position above upper limit
    child.assembly.updateSetpoint(Meters.of(5.0));
    child.assembly.periodic();
    assertEquals(child.setpoint.in(Meters), 1.0);

    // Test between exclusion zones 1 and 2
    parent.position = Meters.of(0.5);

    // Test valid position
    child.assembly.updateSetpoint(Meters.of(0.5));
    child.assembly.periodic();
    assertEquals(child.setpoint.in(Meters), 0.5);

    // Test edge position
    child.assembly.updateSetpoint(Meters.of(1.5));
    child.assembly.periodic();
    assertEquals(child.setpoint.in(Meters), 1.5);

    // Test position below lower limit
    child.assembly.updateSetpoint(Meters.of(-2.0));
    child.assembly.periodic();
    assertEquals(child.setpoint.in(Meters), -0.5);

    // Test position above upper limit
    child.assembly.updateSetpoint(Meters.of(5.0));
    child.assembly.periodic();
    assertEquals(child.setpoint.in(Meters), 1.5);

    // Test between exclusion zones 2 and 3
    parent.position = Meters.of(2.0);

    // Test valid position
    child.assembly.updateSetpoint(Meters.of(0.5));
    child.assembly.periodic();
    assertEquals(child.setpoint.in(Meters), 0.5);

    // Test valid position
    child.assembly.updateSetpoint(Meters.of(1.5));
    child.assembly.periodic();
    assertEquals(child.setpoint.in(Meters), 1.5);

    // Test position below lower limit
    child.assembly.updateSetpoint(Meters.of(-3.0));
    child.assembly.periodic();
    assertEquals(child.setpoint.in(Meters), 0.0);

    // Test position above upper limit
    child.assembly.updateSetpoint(Meters.of(4.0));
    child.assembly.periodic();
    assertEquals(child.setpoint.in(Meters), 2.5);

    // Test after third exclusion zone
    parent.position = Meters.of(4.5);

    // Test valid position
    child.assembly.updateSetpoint(Meters.of(1.5));
    child.assembly.periodic();
    assertEquals(child.setpoint.in(Meters), 1.5);

    // Test valid position
    child.assembly.updateSetpoint(Meters.of(3.0));
    child.assembly.periodic();
    assertEquals(child.setpoint.in(Meters), 3.0);

    // Test position below lower limit
    child.assembly.updateSetpoint(Meters.of(-1.5));
    child.assembly.periodic();
    assertEquals(child.setpoint.in(Meters), 1.0);

    // Test position above upper limit
    child.assembly.updateSetpoint(Meters.of(5.0));
    child.assembly.periodic();
    assertEquals(child.setpoint.in(Meters), 3.0);
  }
}
