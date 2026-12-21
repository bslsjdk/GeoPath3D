package io.geopath3d.validation;

/** Outcome of checking whether one straight movement between two reference positions is legal. */
public record MoveCheck(boolean allowed, double cost, String reason, int collisionChecks) {
    public static MoveCheck allow(double cost, int checks) { return new MoveCheck(true, cost, null, checks); }
    public static MoveCheck reject(String reason, int checks) { return new MoveCheck(false, Double.POSITIVE_INFINITY, reason, checks); }
}
