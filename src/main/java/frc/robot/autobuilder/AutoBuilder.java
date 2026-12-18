package frc.robot.autobuilder;

import java.util.ArrayList;

import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Robot.RobotState;
import frc.robot.util.PBDash;

/**
 * Dynamically creates an autonomous Command from an input string of instructions
 * @author 5985
 */
public abstract class AutoBuilder 
{
  private static ArrayList<Alert> alerts = new ArrayList<>();

  /**
   * Compiles an auto string into a command
   * 
   * @param commandInput The auto string, comprised of instructions seperated by commas.
   *                     Each instruction is a name followed by arguments. Whitespace is ignored. 
   *                     For example, {@code driveto 1 2, waitfor 3, driveto 4 5 6}
   * @return A command that executes the auto string's instructions in sequence
   */
  public static Command compile(RobotState state, String source)
  {
    clearAlerts();
    // Clear the field object we use to display the trajectory
    PBDash.removeFieldObject("Auto Path");
    // driveto 1 2 becomes [Instruction(driveto, [Value(Num, 1), Value(Num, 1)])]
    var instrs = new Parser(source).parse(); 
    return new CommandGen(state).compile(instrs);
  }

  /** 
   * Displays the provided error message on the dashboard.
   */
  protected static void error(Object... message) 
    { alert(AlertType.kError, message); }

  /** 
   * Displays the provided warning message on the dashboard.
   */
  protected static void warning(Object... message) 
    { alert(AlertType.kWarning, message); }

  /** 
   * Displays the provided message on the dashboard with the specified type.
   */
  protected static void alert(AlertType type, Object... message) 
  {
    // StringBuilder used to optimise long, multi-part error messages.
    var builder = new StringBuilder();
    for (var msgPart : message) builder.append(msgPart);

    var alert = new Alert("Auto Errors", builder.toString(), type);
    alert.set(true);
    alerts.add(alert);
  }

  private static void clearAlerts()
  {
    for (var alert : alerts)
      alert.set(false);

    alerts.clear();
  }
}
