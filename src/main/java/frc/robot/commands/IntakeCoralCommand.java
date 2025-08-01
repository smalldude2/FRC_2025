package frc.robot.commands;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.groundIntake.GroundIntake;
import frc.robot.subsystems.indexer.Indexer;
import frc.robot.subsystems.indexer.IndexerPresenceSensor;
import frc.robot.util.Log;

public class IntakeCoralCommand extends Command {
  GroundIntake groundIntake;
  Indexer indexer;
  IndexerPresenceSensor presenceSensor;

  boolean isCoralPresent;
  boolean finished;
  boolean interrupted = false;

  int intakeWaitCount;
  int indexWaitCount;

  public IntakeCoralCommand(GroundIntake groundIntake, Indexer indexer) {
    this.indexer = indexer;
    this.groundIntake = groundIntake;
    this.presenceSensor = indexer.presenceSensor;
    addRequirements(groundIntake);
    addRequirements(indexer);
  }

  public enum State {
    IDLE,
    INTAKING,
    INDEXING,
    FINISHED,
    EXTEND_ERROR,
    INTAKE_ERROR
  }

  private State state = State.IDLE;

  @Override
  public void initialize() {
    intakeWaitCount = 150;
    indexWaitCount = 20;
    finished = false;
    state = State.IDLE;
  }

  @Override
  public void execute() {
    presenceSensor.updateInputs(presenceSensor);
    isCoralPresent = presenceSensor.coralPresent;

    SmartDashboard.putBoolean("CCPres", isCoralPresent);
    SmartDashboard.putString("INState", state.toString());

    switch (state) {
      case IDLE:
        // if (groundIntake.isExtended) {
        state = State.INTAKING;

        // } else {
        // state = State.EXTEND_ERROR;
        // }
        break;

      case INTAKING:
        intakeWaitCount--;
        groundIntake.intake();
        indexer.index();

        if (isCoralPresent) {
          groundIntake.stopIntake();

          state = State.INDEXING;

        } else if (intakeWaitCount < 0 && !isCoralPresent) {
          state = State.INTAKE_ERROR;
        }

        break;

      case INDEXING:
        indexer.slowIndex();
        indexWaitCount--;

        if (indexWaitCount <= 0) {
          state = State.FINISHED;
        }
        break;

      case FINISHED:
        finished = true;
        indexer.stopIndex();
        intakeWaitCount = 150;
        indexWaitCount = 15;
        break;

      case EXTEND_ERROR:
        Log.logf("Intake Error: Cannot intake coral without extending intake.");
        finished = true;
        break;

      case INTAKE_ERROR:
        Log.logf("Intake Error: Failed to intake within 3 seconds.");
        intakeWaitCount = 150;
        indexWaitCount = 15;
        finished = true;
        break;
    }
  }

  @Override
  public void end(boolean interrupted) {
    Log.logf("Intake command end\n");
    groundIntake.stopIntake();
    indexer.stopIndex();
  }

  @Override
  public boolean isFinished() {
    return finished;
  }
}
