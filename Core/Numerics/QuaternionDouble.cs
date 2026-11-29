using System;
using System.Globalization;
using System.Numerics;

namespace HodoMapping.Core.Numerics;

public readonly struct QuaternionDouble : IEquatable<QuaternionDouble>, IFormattable
{
    public readonly double X, Y, Z, W;
    
    private const double SmallAngle = 1e-8;
    
    public QuaternionDouble(double x, double y, double z, double w)
    {
        X = x;
        Y = y;
        Z = z;
        W = w;
    }
    
    public QuaternionDouble(Vector3Double vectorPart, double scalarPart)
        : this(vectorPart.X, vectorPart.Y, vectorPart.Z, scalarPart)
    {
    }
    
    // ------------------------------------------------------------------
    // Constants and Properties
    // ------------------------------------------------------------------
    
    public static QuaternionDouble Identity => new(0.0, 0.0, 0.0, 1.0);
    
    public static QuaternionDouble Zero => default;
    
    public bool IsIdentity => this == Identity;
    
    public Vector3Double VectorPart => new(X, Y, Z);
    
    // ------------------------------------------------------------------
    // Operators
    // ------------------------------------------------------------------
    
    public static QuaternionDouble operator *(QuaternionDouble a, QuaternionDouble b) =>
        new(
            a.W * b.X + a.X * b.W + a.Y * b.Z - a.Z * b.Y,
            a.W * b.Y - a.X * b.Z + a.Y * b.W + a.Z * b.X,
            a.W * b.Z + a.X * b.Y - a.Y * b.X + a.Z * b.W,
            a.W * b.W - a.X * b.X - a.Y * b.Y - a.Z * b.Z);
    public static QuaternionDouble operator *(QuaternionDouble q, double s) =>
        new(q.X * s, q.Y * s, q.Z * s, q.W * s);
    public static QuaternionDouble operator *(double s, QuaternionDouble q) =>
        q * s;
    public static QuaternionDouble operator +(QuaternionDouble a, QuaternionDouble b) =>
        new(a.X + b.X, a.Y + b.Y, a.Z + b.Z, a.W + b.W);
    public static QuaternionDouble operator -(QuaternionDouble a, QuaternionDouble b) =>
        new(a.X - b.X, a.Y - b.Y, a.Z - b.Z, a.W - b.W);
    public static QuaternionDouble operator -(QuaternionDouble q) =>
        new(-q.X, -q.Y, -q.Z, -q.W);
    public static bool operator ==(QuaternionDouble a, QuaternionDouble b) =>
        a.X == b.X && a.Y == b.Y && a.Z == b.Z && a.W == b.W;
    public static bool operator !=(QuaternionDouble a, QuaternionDouble b) =>
        !(a == b);
    
    // ------------------------------------------------------------------
    // Conversions
    // ------------------------------------------------------------------
    
    /// <summary>
    /// Widens a single-precision quaternion.  Lossless, so implicit.
    /// </summary>
    public static implicit operator QuaternionDouble(Quaternion value) =>
        new(value.X, value.Y, value.Z, value.W);
    
    /// <summary>
    /// Narrows to a single-precision quaternion.  Loses precision, so explicit.
    /// </summary>
    public static explicit operator Quaternion(QuaternionDouble value) =>
        new((float)value.X, (float)value.Y, (float)value.Z, (float)value.W);
    
    // ------------------------------------------------------------------
    // Instance Methods
    // ------------------------------------------------------------------
    
    public double Length() => Math.Sqrt(LengthSquared());
    
    public double LengthSquared() => Dot(this, this);
    
    public (double Roll, double Pitch, double Yaw) ToRpy()
    {
        double roll = Math.Atan2(2.0 * (W * X + Y * Z), 1.0 - 2.0 * (X * X + Y * Y));
        double sinPitch = Math.Clamp(2.0 * (W * Y - Z * X), -1.0, 1.0);
        double pitch = Math.Asin(sinPitch);
        double yaw = Math.Atan2(2.0 * (W * Z + X * Y), 1.0 - 2.0 * (Y * Y + Z * Z));
        return (roll, pitch, yaw);
    }
    
    public void Deconstruct(out double x, out double y, out double z, out double w)
    {
        x = X;
        y = Y;
        z = Z;
        w = W;
    }
    
    // ------------------------------------------------------------------
    // Static Methods
    // ------------------------------------------------------------------
    
    public static double Dot(QuaternionDouble left, QuaternionDouble right) =>
        left.X * right.X + left.Y * right.Y + left.Z * right.Z + left.W * right.W;
    
    public static QuaternionDouble Normalize(QuaternionDouble value) =>
        value * (1.0 / value.Length());
    
    public static QuaternionDouble Conjugate(QuaternionDouble value) =>
        new(-value.X, -value.Y, -value.Z, value.W);
    
    public static QuaternionDouble Inverse(QuaternionDouble value) =>
        Conjugate(value) * (1.0 / value.LengthSquared());
    
    public static QuaternionDouble Concatenate(QuaternionDouble first, QuaternionDouble second) =>
        second * first;
    
    public static QuaternionDouble CreateFromAxisAngle(Vector3Double axis, double angle)
    {
        double half = 0.5 * angle;
        return new QuaternionDouble(axis * Math.Sin(half), Math.Cos(half));
    }
    
    public static QuaternionDouble Slerp(QuaternionDouble from, QuaternionDouble to, double t)
    {
        // q and -q are the same rotation; pick the one on from's hemisphere so the
        // interpolation takes the short way around.
        if (Dot(from, to) < 0.0)
        {
            to = -to;
        }
        
        QuaternionDouble relative = Conjugate(from) * to;
        return from * Exp(t * Log(relative));
    }
    
    // ------------------------------------------------------------------
    // Static Methods Additional to Quaternion
    // ------------------------------------------------------------------
    
    public static QuaternionDouble CreateFromRpy(double roll, double pitch, double yaw)
    {
        double cr = Math.Cos(0.5 * roll), sr = Math.Sin(0.5 * roll);
        double cp = Math.Cos(0.5 * pitch), sp = Math.Sin(0.5 * pitch);
        double cy = Math.Cos(0.5 * yaw), sy = Math.Sin(0.5 * yaw);
        
        return new QuaternionDouble(
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy);
    }
    
    public static QuaternionDouble Exp(Vector3Double rotationVector)
    {
        double angle = rotationVector.Length();
        double half = 0.5 * angle;
        
        // sin(theta/2) / theta, with a Taylor series near zero: 1/2 - (theta^2)/48 + ...
        double scale = angle < SmallAngle
            ? 0.5 - angle * angle / 48.0
            : Math.Sin(half) / angle;
        
        return new QuaternionDouble(rotationVector * scale, Math.Cos(half));
    }
    
    public static Vector3Double Log(QuaternionDouble rotation)
    {
        // q and -q are the same rotation; choose w >= 0 for the shorter one.
        if (rotation.W < 0.0)
        {
            rotation = -rotation;
        }
        
        Vector3Double v = rotation.VectorPart;
        double sinHalf = v.Length();
        
        // theta = 2 atan2(|v|, w) is well conditioned everywhere, unlike 2 acos(w) near w = 1.
        double angle = 2.0 * Math.Atan2(sinHalf, rotation.W);
        
        // theta / sin(theta/2), with a Taylor series near zero: 2/w for a unit quaternion,
        // which is accurate to second order.
        double scale = sinHalf < SmallAngle
            ? 2.0 / rotation.W
            : angle / sinHalf;
        
        return v * scale;
    }
    
    // ------------------------------------------------------------------
    // Equality, Hashing, Formatting
    // ------------------------------------------------------------------
    
    public bool Equals(QuaternionDouble other) =>
        X.Equals(other.X) && Y.Equals(other.Y) && Z.Equals(other.Z) && W.Equals(other.W);
    
    public override bool Equals(object? obj) =>
        obj is QuaternionDouble other && Equals(other);
    
    public override int GetHashCode() => HashCode.Combine(X, Y, Z, W);
    
    public override string ToString() => ToString("G", CultureInfo.CurrentCulture);
    
    public string ToString(string? format) => ToString(format, CultureInfo.CurrentCulture);
    
    public string ToString(string? format, IFormatProvider? formatProvider) =>
        "{X:" + X.ToString(format, formatProvider) +
        " Y:" + Y.ToString(format, formatProvider) +
        " Z:" + Z.ToString(format, formatProvider) +
        " W:" + W.ToString(format, formatProvider) + "}";
}
