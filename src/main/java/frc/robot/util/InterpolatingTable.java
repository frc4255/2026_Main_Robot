package frc.robot.util;

import java.util.Map;
import java.util.TreeMap;

/**
 * Minimal linear interpolating table for distance → value lookups. Uses a TreeMap so callers
 * can seed only a handful of calibration points and still get smooth values between them.
 */
public class InterpolatingTable {
    private final TreeMap<Double, Double> table = new TreeMap<>();

    public void put(double key, double value) {
        table.put(key, value);
    }

    public boolean isEmpty() {
        return table.isEmpty();
    }

    /**
     * Returns the interpolated value for the provided key. If outside the bounds, the nearest
     * edge value is returned.
     */
    public double get(double key) {
        if (table.isEmpty()) {
            return 0.0;
        }

        Map.Entry<Double, Double> floor = table.floorEntry(key);
        Map.Entry<Double, Double> ceil = table.ceilingEntry(key);

        if (floor == null) {
            return ceil.getValue();
        }
        if (ceil == null) {
            return floor.getValue();
        }
        if (floor.getKey().equals(ceil.getKey())) {
            return floor.getValue();
        }

        double span = ceil.getKey() - floor.getKey();
        double t = (key - floor.getKey()) / span;
        return floor.getValue() + (ceil.getValue() - floor.getValue()) * t;
    }
}
