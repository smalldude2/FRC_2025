package frc.robot.subsystems.indexer;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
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
  private void index() {
    indexMotor.setSpeed(IndexerConstants.IndexPower);
  }

  private void ejectIndex() {
    indexMotor.setSpeed(IndexerConstants.EjectIndexPower);
  }

  private void slowIndex() {
    indexMotor.setSpeed(IndexerConstants.SlowIndexPower);
  }

  private void stopIndex() {
    indexMotor.setSpeed(0);
  }

  // public void indexCoral() {
  // index();
  // if (presenceSensor.coralPresent) {
  // stopIndex();
  // // Set up log for testing on its own if statement to get connected threshold
  // // voltage
  // }
  // }

  @Override
  public void periodic() {
    presenceSensor.updateInputs();
    SmartDashboard.putString("IndexVolt", presenceSensor.coralPresenceSensorVoltage.toString());
    SmartDashboard.putBoolean("CoralPres", presenceSensor.coralPresent);
  }

  public Command IndexCommand() {
    return startEnd(this::index, this::stopIndex)
        .withDeadline(
            Commands.waitUntil(() -> presenceSensor.coralPresent)
                .andThen(Commands.runOnce(this::slowIndex))
                .andThen(Commands.waitSeconds(0.5)));
  }

  public Command ejectIndexCommand() {
    return Commands.startEnd(this::ejectIndex, this::stopIndex).withTimeout(5);
  }
}
