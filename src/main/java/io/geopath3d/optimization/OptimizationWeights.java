package io.geopath3d.optimization;

/** Non-negative weights for the path cost J = wL*L + wT*T + wC*C + wV*V. */
public record OptimizationWeights(double length, double turns, double clearance, double view) {
    public OptimizationWeights {
        if (length < 0 || turns < 0 || clearance < 0 || view < 0) throw new IllegalArgumentException("weights must be non-negative");
    }
    public static OptimizationWeights minimal() { return new OptimizationWeights(1, 0, 0, 0); }
    public static OptimizationWeights balanced() { return new OptimizationWeights(1, 0.1, 0.2, 0.1); }
}
