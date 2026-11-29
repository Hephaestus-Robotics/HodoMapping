using System;
using System.Globalization;
using System.Numerics;

namespace HodoMapping.Core.Numerics;

public readonly struct Vector3Double : IEquatable<Vector3Double>, IFormattable
{
    public readonly double X, Y, Z;
    
    /// <summary>
    /// Creates a vector from three components.
    /// </summary>
    public Vector3Double(double x, double y, double z)
    {
        X = x;
        Y = y;
        Z = z;
    }
    
    // ------------------------------------------------------------------
    // Constants
    // ------------------------------------------------------------------
    
    public static Vector3Double Zero  => default;
    public static Vector3Double One   => new(1, 1, 1);
    public static Vector3Double UnitX => new(1, 0, 0);
    public static Vector3Double UnitY => new(0, 1, 0);
    public static Vector3Double UnitZ => new(0, 0, 1);
    
    // ------------------------------------------------------------------
    // Operators
    // ------------------------------------------------------------------
    
    public static Vector3Double operator +(Vector3Double a, Vector3Double b) =>
        new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
    public static Vector3Double operator -(Vector3Double a, Vector3Double b) =>
        new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
    public static Vector3Double operator -(Vector3Double v) =>
        new(-v.X, -v.Y, -v.Z);
    public static Vector3Double operator *(Vector3Double v, double s) =>
        new(v.X * s, v.Y * s, v.Z * s);
    public static Vector3Double operator *(double s, Vector3Double v) =>
        v * s;
    public static Vector3Double operator /(Vector3Double v, double s) =>
        new(v.X / s, v.Y / s, v.Z / s);
    public static bool operator ==(Vector3Double a, Vector3Double b) =>
        a.X == b.X && a.Y == b.Y && a.Z == b.Z;
    public static bool operator !=(Vector3Double a, Vector3Double b) =>
        !(a == b);
    
    // ------------------------------------------------------------------
    // Conversions
    // ------------------------------------------------------------------
    
    /// <summary>
    /// Widens a single-precision vector.  Lossless, so implicit.
    /// </summary>
    public static implicit operator Vector3Double(Vector3 value) =>
        new(value.X, value.Y, value.Z);
    
    /// <summary>
    /// Narrows to a single-precision vector.  Loses precision, so explicit.
    /// </summary>
    public static explicit operator Vector3(Vector3Double value) =>
        new((float)value.X, (float)value.Y, (float)value.Z);
    
    // ------------------------------------------------------------------
    // Instance Methods
    // ------------------------------------------------------------------
    
    /// <summary>
    /// Returns the length of this vector object.
    /// </summary>
    public double Length() => Math.Sqrt(LengthSquared());
    
    /// <summary>
    /// Returns the length of the vector squared.
    /// </summary>
    public double LengthSquared() => Dot(this, this);
    
    public bool ApproximatelyEquals(Vector3Double other, double tolerance) =>
        Math.Abs(X - other.X) <= tolerance &&
        Math.Abs(Y - other.Y) <= tolerance &&
        Math.Abs(Z - other.Z) <= tolerance;
    
    public void Deconstruct(out double x, out double y, out double z)
    {
        x = X;
        y = Y;
        z = Z;
    }
    
    // ------------------------------------------------------------------
    // Static Methods
    // ------------------------------------------------------------------
    
    public static double Dot(Vector3Double left, Vector3Double right) =>
        left.X * right.X + left.Y * right.Y + left.Z * right.Z;
    
    public static Vector3Double Cross(Vector3Double left, Vector3Double right) =>
        new(
            left.Y * right.Z - left.Z * right.Y,
            left.Z * right.X - left.X * right.Z,
            left.X * right.Y - left.Y * right.X);
    
    public static Vector3Double Normalize(Vector3Double value) =>
        value / value.Length();
    
    public static Vector3Double Lerp(Vector3Double a, Vector3Double b, double t) =>
        a * (1.0 - t) + b * t;
    
    public static double Distance(Vector3Double a, Vector3Double b) =>
        (a - b).Length();
    
    public static double DistanceSquared(Vector3Double a, Vector3Double b) =>
        (a - b).LengthSquared();
    
    public static Vector3Double Transform(Vector3Double value, QuaternionDouble rotation)
    {
        var u = new Vector3Double(rotation.X, rotation.Y, rotation.Z);
        Vector3Double t = 2.0 * Cross(u, value);
        return value + rotation.W * t + Cross(u, t);
    }
    
    // ------------------------------------------------------------------
    // Equality, Hashing, Formatting
    // ------------------------------------------------------------------
    
    public bool Equals(Vector3Double other) =>
        X.Equals(other.X) && Y.Equals(other.Y) && Z.Equals(other.Z);
    
    public override bool Equals(object? obj) =>
        obj is Vector3Double other && Equals(other);
    
    public override int GetHashCode() => HashCode.Combine(X, Y, Z);
    
    public override string ToString() => ToString("G", CultureInfo.CurrentCulture);
    
    public string ToString(string? format) => ToString(format, CultureInfo.CurrentCulture);
    
    public string ToString(string? format, IFormatProvider? formatProvider)
    {
        string separator = NumberFormatInfo.GetInstance(formatProvider).NumberGroupSeparator;
        return "<" +
               X.ToString(format, formatProvider) + separator + " " +
               Y.ToString(format, formatProvider) + separator + " " +
               Z.ToString(format, formatProvider) + ">";
    }
}
