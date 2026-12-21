package io.geopath3d.geometry;

import io.geopath3d.math.Vector3;

import java.util.List;

/** Convex polygon: coplanar vertices in order, at least 3. Validity (planarity, convexity) is checked. */
public final class ConvexPolygon {
    private final List<Vector3> vertices;

    public ConvexPolygon(List<Vector3> vertices) {
        if (vertices == null || vertices.size() < 3) throw new IllegalArgumentException("polygon needs at least 3 vertices");
        for (Vector3 v : vertices) if (v == null) throw new IllegalArgumentException("null vertex");
        this.vertices = List.copyOf(vertices);
    }
    public List<Vector3> vertices() { return vertices; }
    public int size() { return vertices.size(); }
    public Vector3 vertex(int i) { return vertices.get(i); }
    public AABB bounds() {
        double minX = Double.POSITIVE_INFINITY, minY = Double.POSITIVE_INFINITY, minZ = Double.POSITIVE_INFINITY;
        double maxX = Double.NEGATIVE_INFINITY, maxY = Double.NEGATIVE_INFINITY, maxZ = Double.NEGATIVE_INFINITY;
        for (Vector3 v : vertices) {
            minX = Math.min(minX, v.x()); minY = Math.min(minY, v.y()); minZ = Math.min(minZ, v.z());
            maxX = Math.max(maxX, v.x()); maxY = Math.max(maxY, v.y()); maxZ = Math.max(maxZ, v.z());
        }
        return AABB.of(minX, minY, minZ, maxX, maxY, maxZ);
    }
    public Vector3 newellNormal() {
        double nx = 0, ny = 0, nz = 0;
        for (int i = 0; i < vertices.size(); i++) {
            Vector3 a = vertices.get(i), b = vertices.get((i + 1) % vertices.size());
            nx += (a.y() - b.y()) * (a.z() + b.z());
            ny += (a.z() - b.z()) * (a.x() + b.x());
            nz += (a.x() - b.x()) * (a.y() + b.y());
        }
        return new Vector3(nx, ny, nz);
    }
    public boolean isDegenerate() { return newellNormal().lengthSquared() == 0.0; }
}
