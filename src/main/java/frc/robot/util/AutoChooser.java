package frc.robot.util;

import java.util.LinkedHashMap;
import java.util.Map;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StringArrayPublisher;
import org.wpilib.networktables.StringSubscriber;

/**
 * 2027 stand-in for the removed {@code Telemetry}-backed {@code SendableChooser}.
 *
 * <p>Publishes the option list and a writable "selected" string on NetworkTables so a dashboard
 * (Elastic, AdvantageScope, Shuffleboard-style tooling) can still switch autonomous routines.
 */
public class AutoChooser<T> {
  private final Map<String, T> m_options = new LinkedHashMap<>();
  private final StringArrayPublisher m_optionNames;
  private final StringSubscriber m_selectedIn;
  private String m_defaultName = "";

  public AutoChooser() {
    this("AutoChooser");
  }

  public AutoChooser(String name) {
    var table = NetworkTableInstance.getDefault().getTable("Telemetry").getSubTable(name);
    m_optionNames = table.getStringArrayTopic("options").publish();
    m_selectedIn = table.getStringTopic("selected").subscribe("");
  }

  public void addOption(String name, T value) {
    m_options.put(name, value);
    publishOptions();
  }

  public void setDefaultOption(String name, T value) {
    m_defaultName = name;
    addOption(name, value);
  }

  public String getSelectedName() {
    String requested = m_selectedIn.get();
    if (requested == null || requested.isEmpty() || !m_options.containsKey(requested)) {
      return m_defaultName.isEmpty() ? m_options.keySet().stream().findFirst().orElse("") : m_defaultName;
    }
    return requested;
  }

  public T getSelected() {
    return m_options.get(getSelectedName());
  }

  private void publishOptions() {
    m_optionNames.set(m_options.keySet().toArray(new String[0]));
  }

  public void close() {
    m_optionNames.close();
    m_selectedIn.close();
  }
}
