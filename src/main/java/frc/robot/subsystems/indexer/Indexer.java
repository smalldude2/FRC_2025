package frc.robot.subsystems.indexer;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.motors.MotorSparkMax;
import frc.robot.util.SubsystemDM;

public class Indexer extends SubsystemDM {
  public IndexerPresenceSensor presenceSensor = new IndexerPresenceSensor();
  MotorSparkMax indexMotor =
      new MotorSparkMax(
          null,
          IndexerConstants.IndexMotorCanId,
          0,
          null,
          false,
          IndexerConstants.IndexMotorInverted);

  // Basic methods
  public void index() {
    indexMotor.setSpeed(IndexerConstants.IndexPower);
  }

  public void slowIndex() {
    indexMotor.setSpeed(IndexerConstants.SlowIndexPower);
  }

  public void stopIndex() {
    indexMotor.setSpeed(0);
  }

  public void indexCoral() {
    index();
    if (presenceSensor.coralPresent) {
      stopIndex();

      // Set up log for testing on its own if statement to get connected threshold voltage
    }
  }

  @Override
  public void periodic() {
    presenceSensor.updateInputs(presenceSensor);
    SmartDashboard.putString("Volt", presenceSensor.coralPresenceSensorVoltage.toString());
    SmartDashboard.putBoolean("CPres", presenceSensor.coralPresent);
  }

  public Command IndexCommand() {
    return startEnd(this::indexCoral, this::stopIndex).withTimeout(4);

    //   return new SequentialCommandGroup(
    //       run(() -> IndexCoral()), new WaitCommand(4), run(() -> stopIndexing()));
    // }
  }
}
