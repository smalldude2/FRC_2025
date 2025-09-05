package frc.robot.subsystems.drive;

/**
 * Defines the different types of swerve drive modules that we use and their gear ratios
 *
 * @see <a href="https://www.swervedrivespecialties.com/products/mk4i-swerve-module">Mk4i Spec</a>
 * @see <a href="https://www.swervedrivespecialties.com/products/mk4n-swerve-module">Mk4n Spec</a>
 */

// TODO Logic for gear ratios
public enum SwerveModuleType {
  Mk4iL2(6.75, 21.43),
  Mk4nL2(5.9, 18.75);

  public static final SwerveModuleType DEFAULT = SwerveModuleType.Mk4iL2;

  public final double driveReduction;
  public final double turnReduction;

  SwerveModuleType(double driveGearRatio, double turnGearRatio) {
    this.driveReduction = driveGearRatio;
    this.turnReduction = turnGearRatio;
  }
}
