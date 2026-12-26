package frc.robot.logging;

import edu.wpi.first.wpilibj.DriverStation;
import java.io.BufferedWriter;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardOpenOption;
import java.util.List;
import java.util.Arrays;
import java.util.Map;
import org.littletonrobotics.junction.LogDataReceiver;
import org.littletonrobotics.junction.LogTable;

/**
 * Simple AdvantageKit data receiver that writes every log table to a plain text file.
 * Useful for debugging sim by inspecting all published keys at each timestamp.
 */
public class PlaintextSimLogReceiver implements LogDataReceiver {
    private final Path outputPath;
    private BufferedWriter writer;
    private long lastLoggedTimestampUs = Long.MIN_VALUE;
    private static final long MIN_LOG_PERIOD_US = 333_000; // ~3 Hz
    private static final List<String> ALLOWED_PREFIXES = List.of(
            "Turret/",
            "Sim/Turret/",
            "Sim/Mechanism3d/",
            "Swerve/",
            "Robot Pose2d",
            "Gyro angle"
    );
    private static final List<String> ALWAYS_KEYS = List.of(
            "Turret/ClampedGoalRad",
            "Turret/RobotHeadingRad",
            "Turret/RobotRelSetpointRad",
            "Turret/SetFieldRad",
            "Sim/Turret/TurretDeg"
    );

    public PlaintextSimLogReceiver(Path outputPath) {
        this.outputPath = outputPath;
    }

    @Override
    public void start() {
        try {
            Files.createDirectories(outputPath.getParent());
            writer = Files.newBufferedWriter(
                    outputPath,
                    StandardOpenOption.CREATE,
                    StandardOpenOption.TRUNCATE_EXISTING,
                    StandardOpenOption.WRITE);
            writer.write("# AdvantageKit plaintext log");
            writer.newLine();
        } catch (IOException e) {
            DriverStation.reportError("[PlaintextSimLogReceiver] Failed to open log file: " + e, e.getStackTrace());
        }
    }

    @Override
    public void end() {
        if (writer != null) {
            try {
                writer.flush();
                writer.close();
            } catch (IOException e) {
                DriverStation.reportError("[PlaintextSimLogReceiver] Failed to close log file: " + e, e.getStackTrace());
            }
        }
    }

    @Override
    public synchronized void putTable(LogTable table) throws InterruptedException {
        if (writer == null) {
            return;
        }
        long ts = table.getTimestamp();
        if (lastLoggedTimestampUs != Long.MIN_VALUE && (ts - lastLoggedTimestampUs) < MIN_LOG_PERIOD_US) {
            return;
        }
        boolean wroteAny = false;
        try {
            for (Map.Entry<String, LogTable.LogValue> entry : table.getAll(false).entrySet()) {
                String key = entry.getKey();
                if (!shouldLog(key)) {
                    continue;
                }
                if (!wroteAny) {
                    writer.write("timestamp_us=" + ts);
                    writer.newLine();
                    wroteAny = true;
                }
                writer.write(key + "=" + formatValue(entry.getValue()));
                writer.newLine();
            }
            if (wroteAny) {
                lastLoggedTimestampUs = ts;
                writer.write("---");
                writer.newLine();
                writer.flush();
            }
        } catch (IOException e) {
            DriverStation.reportError("[PlaintextSimLogReceiver] Failed to write log: " + e, e.getStackTrace());
        }
    }

    private boolean shouldLog(String key) {
        String normalized = key.startsWith("/") ? key.substring(1) : key;
        // Exact-key allowlist
        for (String match : ALWAYS_KEYS) {
            if (normalized.equals(match) || key.equals(match)) {
                return true;
            }
        }
        // Prefix allowlist
        for (String prefix : ALLOWED_PREFIXES) {
            if (normalized.startsWith(prefix) || key.startsWith(prefix)) {
                return true;
            }
        }
        // Fallback substring for turret signals if naming differs slightly
        if (normalized.contains("Turret") || key.contains("Turret")) {
            return true;
        }
        return false;
    }

    private String formatValue(LogTable.LogValue value) {
        switch (value.type) {
            case Raw:
                return Arrays.toString(value.getRaw());
            case Boolean:
                return Boolean.toString(value.getBoolean());
            case Integer:
                return Long.toString(value.getInteger());
            case Float:
                return Float.toString(value.getFloat());
            case Double:
                return Double.toString(value.getDouble());
            case String:
                return value.getString();
            case BooleanArray:
                return Arrays.toString(value.getBooleanArray());
            case IntegerArray:
                return Arrays.toString(value.getIntegerArray());
            case FloatArray:
                return Arrays.toString(value.getFloatArray());
            case DoubleArray:
                return Arrays.toString(value.getDoubleArray());
            case StringArray:
                return Arrays.toString(value.getStringArray());
            default:
                return "";
        }
    }
}
