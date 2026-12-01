package frc.robot.subsystems.Shooter.kicker;
// package frc.robot.subsystems.Shooter.kicker;

// import static edu.wpi.first.units.Units.Seconds;
// import static edu.wpi.first.units.Units.Volts;

// import org.littletonrobotics.junction.Logger;

// import edu.wpi.first.wpilibj2.command.Command;
// import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
// import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Config;
// import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
// import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Mechanism;

// public class KickerSysid {
//     private SysIdRoutine routine;
    
//         public KickerSysid(kickerSubsystem kicker) {
//             routine = new SysIdRoutine(
//             new Config(
//                 null, null, null,  
//                 (state) -> Logger.recordOutput("Shooter/Kicker/SYSID/State", state.toString())
//             ),
//             new Mechanism(
//                 volts -> kicker.setVoltage(volts.in(Volts)),
//                 null,
//                  kicker
//             )
//         );
//     }

//     public Command getKickerQuasistatic(Direction direction) {
//         return routine.quasistatic(direction);
//     }

//     public Command getKickerDynamic(Direction direction) {
//         return routine.dynamic(direction);
//     }
// }