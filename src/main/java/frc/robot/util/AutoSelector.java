package frc.robot.util;

import java.io.IOException;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Objects;
import java.util.function.BooleanSupplier;

import org.json.simple.parser.ParseException;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.PathPlannerAuto;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotState;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.Robot;

/**
 * The auto chooser ("chooser") and side chooser ("sideChooser") on the dashboard. Every PathPlanner auto is loaded
 * twice: normal (right side) and mirrored (left side). While disabled, the chosen auto's path is drawn on the field
 * widget.
 */
public final class AutoSelector {
    private AutoSelector() {}

    private static LoggedDashboardChooser<Command> autoChooser;
    private static LoggedDashboardChooser<String> sideChooser;

    /** The mirrored version of every auto, by auto name. */
    private static final HashMap<String, Command> mirroredAutos = new HashMap<>();

    /**
     * True on the first call after the chosen auto changes. The first auto name is "InstantCommand" (the default
     * "Do Nothing" option), so it is not counted as a change.
     */
    private static final BooleanSupplier autoChoiceChanged = new BooleanSupplier() {
        private String lastAutoName = "InstantCommand";

        @Override
        public boolean getAsBoolean() {
            if (autoChooser.get() == null) {
                return false;
            }

            String currentAutoName = autoChooser.get().getName();

            try {
                return !Objects.equals(lastAutoName, currentAutoName);
            } finally {
                lastAutoName = currentAutoName;
            }
        }
    };

    /**
     * Loads every PathPlanner auto (an auto that fails to load is skipped with an error), builds the choosers and the
     * field-preview triggers. Call once from RobotContainer, after the named commands are registered.
     */
    public static void configure() {
        List<String> autoNames = AutoBuilder.getAllAutoNames();

        autoChooser = new LoggedDashboardChooser<>("chooser");

        for (String autoName : autoNames) {
            System.out.println("Loading auto: " + autoName);
            try {
                PathPlannerAuto auto = new PathPlannerAuto(autoName);
                PathPlannerAuto mirrored = new PathPlannerAuto(autoName, true);
                autoChooser.addOption(auto.getName(), auto);
                mirroredAutos.put(autoName, mirrored);
            } catch (Exception e) {
                DriverStation.reportError("Skipping broken auto '" + autoName + "': " + e.getMessage(),
                        e.getStackTrace());
            }
        }

        autoChooser.addDefaultOption("Do Nothing", new InstantCommand());
        SmartDashboard.putData("chooser", autoChooser.getSendableChooser());

        new Trigger(RobotState::isEnabled).and(RobotState::isTeleop)
                .onTrue(new InstantCommand(() -> Robot.clearObjectPoseField("AutoPath")).ignoringDisable(true));
        new Trigger(RobotState::isDisabled).and(autoChoiceChanged).onTrue(
                new InstantCommand(() -> updateFieldFromAuto(autoChooser.get().getName())).ignoringDisable(true));

        sideChooser = new LoggedDashboardChooser<>("sideChooser");
        sideChooser.addDefaultOption("right", "right");
        sideChooser.addOption("left", "left");
        SmartDashboard.putData("sideChooser", sideChooser.getSendableChooser());
    }

    /**
     * Gets the auto to run.
     *
     * @return the chosen auto, mirrored when the side chooser says "left"
     */
    public static Command getAuto() {
        Command selected = autoChooser.get();
        if (sideChooser.get().equals("right")) {
            return selected;
        }
        return mirroredAutos.getOrDefault(selected.getName(), selected);
    }

    /**
     * Draws an auto's paths on the field widget as "AutoPath".
     *
     * @param autoName the PathPlanner auto name
     */
    private static void updateFieldFromAuto(String autoName) {
        List<Pose2d> poses = new ArrayList<>();

        try {
            PathPlannerAuto.getPathGroupFromAutoFile(autoName).forEach(path -> poses.addAll(path.getPathPoses()));
        } catch (IOException | ParseException e) {
            DriverStation.reportError("Error loading auto path", e.getStackTrace());
        }

        Robot.setTrajectoryField("AutoPath", poses);
    }
}
