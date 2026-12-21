package io.geopath3d.view;

import io.geopath3d.math.Angles;
import io.geopath3d.math.Vector3;

import java.util.ArrayList;
import java.util.List;

/**
 * Produces camera orientation trajectories along a geometric path. Never modifies the path and
 * never moves the collision box. Supports: face travel direction, track a target, blend both,
 * and a maximum angular rotation rate per waypoint.
 */
public final class ViewPlanner {
    private final double maxRotationPerSample; // radians per waypoint transition

    public ViewPlanner(double maxRotationPerSample) {
        if (!(maxRotationPerSample > 0) || !Double.isFinite(maxRotationPerSample)) {
            throw new IllegalArgumentException("maxRotationPerSample must be > 0");
        }
        this.maxRotationPerSample = maxRotationPerSample;
    }

    /** Face the movement direction at each waypoint. */
    public List<CameraPose> faceTravelDirection(List<Vector3> waypoints, Vector3 eyeOffset) {
        List<CameraPose> out = new ArrayList<>(waypoints.size());
        for (int i = 0; i < waypoints.size(); i++) {
            Vector3 dir;
            if (i + 1 < waypoints.size()) dir = waypoints.get(i + 1).subtract(waypoints.get(i));
            else if (i > 0) dir = waypoints.get(i).subtract(waypoints.get(i - 1));
            else dir = new Vector3(0, 0, 1);
            ViewDirection desired = ViewDirection.fromVector(dir);
            ViewDirection actual = (i == 0) ? desired : limitRotation(out.get(i - 1).direction(), desired);
            out.add(new CameraPose(waypoints.get(i).add(eyeOffset), actual));
        }
        return out;
    }

    /** Keep a fixed world target in view, within the configured rotation rate. */
    public List<CameraPose> trackTarget(List<Vector3> waypoints, Vector3 eyeOffset, Vector3 target) {
        List<CameraPose> out = new ArrayList<>(waypoints.size());
        ViewDirection previous = null;
        for (Vector3 p : waypoints) {
            Vector3 eye = p.add(eyeOffset);
            ViewDirection desired = ViewDirection.fromVector(target.subtract(eye));
            ViewDirection actual = previous == null ? desired : limitRotation(previous, desired);
            out.add(new CameraPose(eye, actual));
            previous = actual;
        }
        return out;
    }

    /** Blend travel direction and target tracking: t=0 pure travel, t=1 pure target. */
    public List<CameraPose> blended(List<Vector3> waypoints, Vector3 eyeOffset, Vector3 target, double t) {
        if (!(t >= 0 && t <= 1)) throw new IllegalArgumentException("blend t must be in [0,1]");
        List<CameraPose> travel = faceTravelDirection(waypoints, eyeOffset);
        List<CameraPose> track = trackTarget(waypoints, eyeOffset, target);
        List<CameraPose> out = new ArrayList<>(waypoints.size());
        for (int i = 0; i < waypoints.size(); i++) {
            ViewDirection d = travel.get(i).direction().interpolate(track.get(i).direction(), t);
            out.add(new CameraPose(travel.get(i).position(), d));
        }
        return out;
    }

    /** Total angular change cost of a camera trajectory (sum of |dyaw| + |dpitch|). */
    public double angularCost(List<CameraPose> poses) {
        double cost = 0;
        for (int i = 1; i < poses.size(); i++) {
            double[] d = poses.get(i - 1).direction().deltaTo(poses.get(i).direction());
            cost += Math.abs(d[0]) + Math.abs(d[1]);
        }
        return cost;
    }

    private ViewDirection limitRotation(ViewDirection from, ViewDirection to) {
        double[] d = from.deltaTo(to);
        double dyaw = clamp(d[0], maxRotationPerSample);
        double dpitch = clamp(d[1], maxRotationPerSample);
        return new ViewDirection(Angles.normalizeYaw(from.yaw() + dyaw), from.pitch() + dpitch);
    }

    private static double clamp(double v, double limit) {
        return Math.max(-limit, Math.min(limit, v));
    }
}
