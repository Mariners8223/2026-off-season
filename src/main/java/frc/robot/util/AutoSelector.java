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
 * The auto chooser ("chooser") and side chooser ("sideChooser") on the dashboard.
 * Every PathPlanner auto is added twice: normal (right side) and mirrored (left side).
 * While disabled, the chosen auto's path is drawn on the field widget.
 */
public final class AutoSelector {
    private AutoSelector() {}

    private static LoggedDashboardChooser<Command> autoChooser;
    private static LoggedDashboardChooser<String> sideChooser;
    private static final HashMap<String, Command> mirroredAutoMap = new HashMap<>();

    /** Builds the choosers and the field-preview triggers. Call once from RobotContainer. */
    public static void configure() {
        List<String> namesOfAutos = AutoBuilder.getAllAutoNames();

        autoChooser = new LoggedDashboardChooser<>("chooser");

        for (String autoName : namesOfAutos) {
            System.out.println("Loading auto: " + autoName);
            try {
                PathPlannerAuto auto = new PathPlannerAuto(autoName);
                PathPlannerAuto mirrored = new PathPlannerAuto(autoName, true);
                autoChooser.addOption(auto.getName(), auto);
                mirroredAutoMap.put(autoName, mirrored);
            } catch (Exception e) {
                DriverStation.reportError("Skipping broken auto '" + autoName + "': " + e.getMessage(),
                        e.getStackTrace());
            }
        }

        autoChooser.addDefaultOption("Do Nothing", new InstantCommand());
        SmartDashboard.putData("chooser", autoChooser.getSendableChooser());

        new Trigger(RobotState::isEnabled).and(RobotState::isTeleop)
                .onTrue(new InstantCommand(() -> Robot.clearObjectPoseField("AutoPath")).ignoringDisable(true));
        new Trigger(RobotState::isDisabled).and(checkForPathChoiceUpdate).onTrue(
                new InstantCommand(() -> updateFieldFromAuto(autoChooser.get().getName())).ignoringDisable(true));

        sideChooser = new LoggedDashboardChooser<>("sideChooser");
        sideChooser.addDefaultOption("right", "right");
        sideChooser.addOption("left", "left");
        SmartDashboard.putData("sideChooser", sideChooser.getSendableChooser());
    }

    /** The chosen auto, mirrored when the side chooser says "left". */
    public static Command getAuto() {
        Command selected = autoChooser.get();
        if (sideChooser.get().equals("right"))
            return selected;
        return mirroredAutoMap.getOrDefault(selected.getName(), selected);
    }

    private static void updateFieldFromAuto(String autoName) {
        List<Pose2d> poses = new ArrayList<>();

        try {
            PathPlannerAuto.getPathGroupFromAutoFile(autoName).forEach(path -> {
                poses.addAll(path.getPathPoses());
            });
        } catch (IOException | ParseException e) {
            DriverStation.reportError("Error loading auto path", e.getStackTrace());
        }

        Robot.setTrajectoryField("AutoPath", poses);
    }

    private static final BooleanSupplier checkForPathChoiceUpdate = new BooleanSupplier() {
        private String lastAutoName = "InstantCommand";

        @Override
        public boolean getAsBoolean() {
            if (autoChooser.get() == null)
                return false;

            String currentAutoName = autoChooser.get().getName();

            try {
                return !Objects.equals(lastAutoName, currentAutoName);
            } finally {
                lastAutoName = currentAutoName;
            }
        }
    };
}
