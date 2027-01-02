package first.robot.mechanisms;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.tunable.Selectable;
import org.wpilib.command3.Command;
import first.robot.mechanisms.Drive.Drive;
import first.robot.mechanisms.Vision.Vision;

import static org.wpilib.units.Units.Seconds;

import java.util.List;

public final class Autos {
        private static final Selectable<Command> chooser = new Selectable<>();

        private static final Drive drive = Drive.getInstance();
        @SuppressWarnings("unused")
        private static final Vision vision = Vision.getInstance();

        private Autos() {
        }

        public static Command getAuto() {
                return chooser.getSelected();
        }

        public static void putChooser() {
                chooser.addDefault("null", null);
                makeAutos();
                for (AutoDefinition autoDefinition : AUTOS) {
                        chooser.add(autoDefinition.name(), autoDefinition.command());
                }
                // TODO: do i need to log the tunable?

        }

        // could make private static commands here if i am going to reuse them

        private static void makeAutos() {
                AUTOS = List.of(
                        // auto("pathplaner path 1", drive.pathplanerCommand())
                        auto("BLine path 1", drive.commandFromPath(drive.pathFromString("Path 1"))),
                        auto("BLine to a point", drive.commandFromPath(drive.pathFromPose(new Pose2d(3, 3, Rotation2d.ZERO))))
                                
                );
        }

        private static List<AutoDefinition> AUTOS = null;

        private static AutoDefinition auto(String name, Command... commands) {
                Command auto = Command.sequence(commands).named(name);
                // auto.setName(name);
                return new AutoDefinition(name, auto);
        }

        public static Command waitSeconds(double seconds) {
                return Command.waitFor(Seconds.of(seconds)).named("Wait command for: " + seconds);
        }

        private record AutoDefinition(String name, Command command) {
        }

}
