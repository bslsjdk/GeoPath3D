package io.geopath3d.math;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

class MathTest {
    private static final NumericTolerance T = NumericTolerance.DEFAULT;

    @Test void vectorBasics() {
        Vector3 a = new Vector3(1, 2, 3), b = new Vector3(4, 5, 6);
        assertEquals(new Vector3(5, 7, 9), a.add(b));
        assertEquals(new Vector3(-3, -3, -3), a.subtract(b));
        assertEquals(new Vector3(2, 4, 6), a.scale(2));
        assertEquals(32.0, a.dot(b), 1e-12);
        assertEquals(new Vector3(-3, 6, -3), a.cross(b));
        assertEquals(Math.sqrt(14), a.length(), 1e-12);
        assertEquals(14.0, a.lengthSquared(), 0.0);
        assertEquals(0.0, a.distance(a), 0.0);
        assertTrue(a.normalize(T).length() == 1.0);
        assertNull(Vector3.ZERO.tryNormalize(T));
        assertThrows(IllegalArgumentException.class, () -> Vector3.ZERO.normalize(T));
        assertThrows(IllegalArgumentException.class, () -> new Vector3(Double.NaN, 0, 0));
        assertThrows(IllegalArgumentException.class, () -> new Vector3(Double.POSITIVE_INFINITY, 0, 0));
        assertEquals(new Vector3(0, 0, 0), Vector3.UNIT_X.cross(Vector3.UNIT_Y).subtract(Vector3.UNIT_Z));
        assertEquals(Math.PI / 2, Vector3.UNIT_X.angleTo(Vector3.UNIT_Y, T), 1e-12);
        assertTrue(a.lerp(b, 0.5).approxEquals(new Vector3(2.5, 3.5, 4.5), T));
    }

    @Test void vector2Basics() {
        Vector2 a = new Vector2(1, 0), b = new Vector2(0, 1);
        assertEquals(0.0, a.dot(b), 0.0);
        assertEquals(1.0, a.cross(b), 0.0);
        assertEquals(Math.PI / 2, a.angleTo(b, T), 1e-12);
        assertEquals(new Vector2(0.5, 0.5), a.lerp(b, 0.5));
        assertNull(Vector2.ZERO.tryNormalize(T));
    }

    @Test void matrix3And4() {
        Matrix3 r = Matrix3.rotationY(Math.PI / 2);
        Vector3 v = r.transform(Vector3.UNIT_X);
        assertTrue(v.approxEquals(new Vector3(0, 0, -1), T));
        Matrix3 inv = r.inverse();
        assertTrue(inv.multiply(r).transform(Vector3.UNIT_Y).approxEquals(Vector3.UNIT_Y, T));
        assertEquals(1.0, r.determinant(), 1e-12);
        assertTrue(r.isOrthonormal(T));
        assertThrows(ArithmeticException.class, () -> Matrix3.scale(0, 1, 1).inverse());

        Matrix4 t1 = Matrix4.translation(1, 2, 3);
        Matrix4 t2 = Matrix4.translation(10, 20, 30);
        assertEquals(new Vector3(11, 22, 33), t1.multiply(t2).transformPoint(Vector3.ZERO));
        Matrix4 m = Matrix4.fromMatrix3(Matrix3.rotationZ(Math.PI / 2)).multiply(t1);
        // M = R * T: translation applied first, then rotation about Z
        assertTrue(m.transformPoint(new Vector3(1, 0, 0)).approxEquals(new Vector3(-2, 2, 3), T));
        Matrix4 id = m.multiply(m.inverse());
        assertTrue(id.transformPoint(new Vector3(5, 6, 7)).approxEquals(new Vector3(5, 6, 7), T));
    }

    @Test void quaternionAndTransform() {
        Quaternion q = Quaternion.fromAxisAngle(Vector3.UNIT_Z, Math.PI / 2);
        assertTrue(q.rotate(Vector3.UNIT_X).approxEquals(Vector3.UNIT_Y, T));
        assertTrue(q.toMatrix().transform(Vector3.UNIT_X).approxEquals(Vector3.UNIT_Y, T));
        Quaternion back = Quaternion.fromMatrix(q.toMatrix());
        assertTrue(q.approxEquals(back, T) || new Quaternion(-q.w(), -q.x(), -q.y(), -q.z()).approxEquals(back, T));
        Quaternion half = Quaternion.slerp(Quaternion.IDENTITY, q, 0.5);
        assertTrue(half.rotate(Vector3.UNIT_X).approxEquals(new Vector3(Math.sqrt(0.5), Math.sqrt(0.5), 0), T));
        assertThrows(IllegalArgumentException.class, () -> new Quaternion(0, 0, 0, 0));
        assertThrows(IllegalArgumentException.class, () -> Quaternion.of(0, 0, 0, 0));

        Transform3D tr = Transform3D.of(q, new Vector3(1, 2, 3));
        Vector3 p = tr.transformPoint(Vector3.UNIT_X);
        assertTrue(p.approxEquals(new Vector3(1, 3, 3), T));
        assertTrue(tr.inverse().transformPoint(p).approxEquals(Vector3.UNIT_X, T));
        Transform3D composed = tr.compose(Transform3D.translation(1, 0, 0));
        assertTrue(composed.transformPoint(Vector3.UNIT_X).approxEquals(new Vector3(1, 4, 3), T));
    }

    @Test void anglesConvention() {
        assertTrue(Angles.direction(0, 0).approxEquals(new Vector3(0, 0, 1), T));
        assertTrue(Angles.direction(Math.PI / 2, 0).approxEquals(new Vector3(-1, 0, 0), T));
        assertTrue(Angles.direction(0, Math.PI / 2).approxEquals(new Vector3(0, -1, 0), T));
        assertTrue(Angles.direction(0, -Math.PI / 2).approxEquals(new Vector3(0, 1, 0), T));
        double[] yp = Angles.yawPitch(new Vector3(-1, 0, 0));
        assertEquals(Math.PI / 2, yp[0], 1e-12);
        assertEquals(0.0, yp[1], 1e-12);
        assertEquals(-Math.PI, Angles.normalizeYaw(Math.PI), 1e-12);
        assertEquals(Math.PI - 0.1, Angles.normalizeYaw(-Math.PI - 0.1), 1e-12);
        assertEquals(0.0, Angles.clampPitch(10.0) - Math.PI / 2, 1e-12);
    }

    @Test void toleranceDimensionality() {
        assertTrue(T.lengthEquals(1.0, 1.0 + 5e-10, 1.0));
        assertFalse(T.lengthEquals(1.0, 1.0 + 5e-8, 1.0));
        assertTrue(T.isZeroLength(1e-10, 0));
        assertTrue(T.angularEquals(0.0, 5e-11));
        assertFalse(T.angularEquals(0.0, 1e-9));
        assertTrue(T.areaEpsilon(1.0) >= T.absoluteLengthTolerance());
        assertTrue(T.volumeEpsilon(1.0) >= T.areaEpsilon(1.0));
    }
}
