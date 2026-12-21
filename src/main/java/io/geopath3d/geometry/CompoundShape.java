package io.geopath3d.geometry;

import io.geopath3d.math.Transform3D;

import java.util.ArrayList;
import java.util.List;

/** Union of child shapes in a shared local frame. An empty compound is rejected. */
public final class CompoundShape implements Shape3D {
    private final List<Shape3D> children;
    private final AABB localBounds;

    public CompoundShape(List<Shape3D> children) {
        if (children == null || children.isEmpty()) throw new IllegalArgumentException("CompoundShape requires at least one child");
        List<Shape3D> copy = new ArrayList<>(children.size());
        for (Shape3D s : children) {
            if (s == null) throw new IllegalArgumentException("null child shape");
            copy.add(s);
        }
        this.children = List.copyOf(copy);
        AABB b = this.children.get(0).localBounds();
        for (int i = 1; i < this.children.size(); i++) b = b.union(this.children.get(i).localBounds());
        this.localBounds = b;
    }

    public static CompoundShape ofAabbs(List<AABB> boxes) {
        List<Shape3D> shapes = new ArrayList<>(boxes.size());
        for (AABB b : boxes) shapes.add(new BoxShape(b));
        return new CompoundShape(shapes);
    }

    public List<Shape3D> children() { return children; }
    public int size() { return children.size(); }
    @Override public AABB localBounds() { return localBounds; }
    @Override public AABB worldBounds(Transform3D transform) {
        AABB b = children.get(0).worldBounds(transform);
        for (int i = 1; i < children.size(); i++) b = b.union(children.get(i).worldBounds(transform));
        return b;
    }
}
