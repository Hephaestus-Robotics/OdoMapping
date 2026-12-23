using System.Globalization;
using System.Numerics;

namespace OdoMapping.Core.Numerics;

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
    
    /// <summary>
    /// The vector (0, 0, 0).
    /// </summary>
    public static Vector3Double Zero  => default;
    
    /// <summary>
    /// The vector (1, 1, 1).
    /// </summary>
    public static Vector3Double One   => new(1, 1, 1);
    
    /// <summary>
    /// The vector (1, 0, 0).  In ROS (REP-103), forward.
    /// </summary>
    public static Vector3Double UnitX => new(1, 0, 0);
    
    /// <summary>
    /// The vector (0, 1, 0).  In ROS (REP-103), left.
    /// </summary>
    public static Vector3Double UnitY => new(0, 1, 0);
    
    /// <summary>
    /// The vector (0, 0, 1).  In ROS (REP-103), up.
    /// </summary>
    public static Vector3Double UnitZ => new(0, 0, 1);
    
    // ------------------------------------------------------------------
    // Operators
    // ------------------------------------------------------------------
    
    /// <summary>
    /// Adds two vectors component-wise.
    /// </summary>
    public static Vector3Double operator +(Vector3Double a, Vector3Double b) =>
        new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
    
    /// <summary>
    /// Subtracts <paramref name="right"/> from <paramref name="left"/> component-wise.
    /// </summary>
    public static Vector3Double operator -(Vector3Double a, Vector3Double b) =>
        new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
    
    /// <summary>
    /// Negates each component.
    /// </summary>
    public static Vector3Double operator -(Vector3Double v) =>
        new(-v.X, -v.Y, -v.Z);
    
    /// <summary>
    /// Multiplies each component by a scalar.
    /// </summary>
    public static Vector3Double operator *(Vector3Double v, double s) =>
        new(v.X * s, v.Y * s, v.Z * s);
    
    /// <summary>
    /// Multiplies each component by a scalar.
    /// </summary>
    public static Vector3Double operator *(double s, Vector3Double v) =>
        v * s;
    
    /// <summary>
    /// Divides each component by a scalar.  Dividing by zero produces infinities or NaN,
    /// as with <see cref="System.Numerics.Vector3"/>; no exception is thrown.
    /// </summary>
    /// <returns></returns>
    public static Vector3Double operator /(Vector3Double v, double s) =>
        new(v.X / s, v.Y / s, v.Z / s);
    
    /// <summary>
    /// Exact component-wise comparison using <c>==</c> (NaN is never equal).
    /// </summary>
    public static bool operator ==(Vector3Double a, Vector3Double b) =>
        a.X == b.X && a.Y == b.Y && a.Z == b.Z;
    
    /// <summary>
    /// Negation of <c>==</c>.
    /// </summary>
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
    
    /// <summary>
    /// True when no component is NaN or infinite.
    /// </summary>
    public bool IsFinite => double.IsFinite(X) && double.IsFinite(Y) && double.IsFinite(Z);
    
    /// <summary>
    /// True when every component of this vector is within <paramref name="tolerance"/>
    /// of the corresponding component of <paramref name="other"/>.
    /// </summary>
    public bool ApproximatelyEquals(Vector3Double other, double tolerance) =>
        Math.Abs(X - other.X) <= tolerance &&
        Math.Abs(Y - other.Y) <= tolerance &&
        Math.Abs(Z - other.Z) <= tolerance;
    
    /// <summary>
    /// Deconstructs into components, so <c>var (x, y, z) = v;</c> works.
    /// </summary>
    public void Deconstruct(out double x, out double y, out double z)
    {
        x = X;
        y = Y;
        z = Z;
    }
    
    // ------------------------------------------------------------------
    // Static Methods
    // ------------------------------------------------------------------
    
    /// <summary>
    /// The dot product of two vectors.
    /// </summary>
    public static double Dot(Vector3Double left, Vector3Double right) =>
        left.X * right.X + left.Y * right.Y + left.Z * right.Z;
    
    /// <summary>
    /// The cross product of two vectors (right-handed).
    /// </summary>
    public static Vector3Double Cross(Vector3Double left, Vector3Double right) =>
        new(
            left.Y * right.Z - left.Z * right.Y,
            left.Z * right.X - left.X * right.Z,
            left.X * right.Y - left.Y * right.X);
    
    /// <summary>
    /// Returns a unit vector in the same direction.  A zero vector produces NaN components,
    /// as with <see cref="System.Numerics.Vector3.Normalize"/>.
    /// </summary>
    public static Vector3Double Normalize(Vector3Double value) =>
        value / value.Length();
    
    /// <summary>
    /// Linear interpolation.  Written as a(1 - t) + bt so that t = 0 and t = 1
    /// return the endpoints exactly.
    /// </summary>
    public static Vector3Double Lerp(Vector3Double a, Vector3Double b, double t) =>
        a * (1.0 - t) + b * t;
    
    /// <summary>
    /// The distance between two points.
    /// </summary>
    public static double Distance(Vector3Double a, Vector3Double b) =>
        (a - b).Length();
    
    /// <summary>
    /// The squared distance between two points.
    /// </summary>
    public static double DistanceSquared(Vector3Double a, Vector3Double b) =>
        (a - b).LengthSquared();
    
    /// <summary>
    /// Rotates a vector by a quaternion, as <see cref="System.Numerics.Vector3.Transform(Vector3, Quaternion)"/>
    /// does.  Assumes <paramref name="rotation"/> is a unit quaternion.
    /// </summary>
    public static Vector3Double Transform(Vector3Double value, QuaternionDouble rotation)
    {
        var u = new Vector3Double(rotation.X, rotation.Y, rotation.Z);
        Vector3Double t = 2.0 * Cross(u, value);
        return value + rotation.W * t + Cross(u, t);
    }
    
    // ------------------------------------------------------------------
    // Equality, Hashing, Formatting
    // ------------------------------------------------------------------
    
    /// <summary>
    /// Exact component-wise equality using <see cref="double.Equals(double)"/> (NaN equals NaN).
    /// </summary>
    public bool Equals(Vector3Double other) =>
        X.Equals(other.X) && Y.Equals(other.Y) && Z.Equals(other.Z);
    
    /// <inheritdoc/>
    public override bool Equals(object? obj) =>
        obj is Vector3Double other && Equals(other);
    
    /// <inheritdoc/>
    public override int GetHashCode() => HashCode.Combine(X, Y, Z);
    
    /// <summary>
    /// Formats as &lt;X, Y, Z&gt; using the current culture, like <see cref="System.Numerics.Vector3"/>.
    /// </summary>
    public override string ToString() => ToString("G", CultureInfo.CurrentCulture);
    
    /// <summary>
    /// Formats each component with <paramref name="format"/> using the current culture.
    /// </summary>
    public string ToString(string? format) => ToString(format, CultureInfo.CurrentCulture);
    
    /// <summary>
    /// Formats each component with <paramref name="format"/> and <paramref name="formatProvider"/>.
    /// </summary>
    public string ToString(string? format, IFormatProvider? formatProvider)
    {
        string separator = NumberFormatInfo.GetInstance(formatProvider).NumberGroupSeparator;
        return "<" +
               X.ToString(format, formatProvider) + separator + " " +
               Y.ToString(format, formatProvider) + separator + " " +
               Z.ToString(format, formatProvider) + ">";
    }
}
