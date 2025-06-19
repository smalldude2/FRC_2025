package frc.robot.subsystems.indexer;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import frc.robot.util.SubsystemDM;

public class Indexer extends SubsystemDM {
    IndexerPresenceSensor presenceSensor = new IndexerPresenceSensor();
    MotorSparkMax indexMotor = new MotorSparkMax(null, IndexerConstants.IndexMotorCanId, 0,
     null, false, IndexerConstants.IndexMotorInverted);

    public Indexer() {
        // Implementation code
    }

    // Basic methods
    public void index() {
        indexMotor.setSpeed(IndexerConstants.IndexPower);
    }

    public void stopIndexing() {
        indexMotor.setSpeed(0);
    }

    public void IndexCoral() {
        index();
        if (presenceSensor.coralPresent) {
            stopIndexing();
        }
    }

    public Command IndexCommand() {
        return new SequentialCommandGroup(
            run(() -> IndexCoral()),
            new WaitCommand(3),
            run(() -> stopIndexing())
        );
    }
}
