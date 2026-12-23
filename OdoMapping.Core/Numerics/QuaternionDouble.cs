using System.Globalization;
using System.Numerics;

namespace OdoMapping.Core.Numerics;

/// <summary>
/// A quaternion with double-precision components, used to represent 3D rotations.
/// Mirrors the API of <see cref="System.Numerics.Quaternion"/>, which is single precision.
/// </summary>
public readonly struct QuaternionDouble : IEquatable<QuaternionDouble>, IFormattable
{
    public readonly double X, Y, Z, W;
    
    // Below this rotation angle (radians), Exp and Log switch to Taylor series
    // to avoid dividing by values near zero.
    private const double SmallAngle = 1e-8;
    
    /// <summary>
    /// Creates a quaternion from four components.
    /// </summary>\
    public QuaternionDouble(double x, double y, double z, double w)
    {
        X = x;
        Y = y;
        Z = z;
        W = w;
    }
    
    /// <summary>
    /// Creates a quaternion from a vector part and a scalar part.
    /// </summary>
    public QuaternionDouble(Vector3Double vectorPart, double scalarPart)
        : this(vectorPart.X, vectorPart.Y, vectorPart.Z, scalarPart)
    {
    }
    
    // ------------------------------------------------------------------
    // Constants and Properties
    // ------------------------------------------------------------------
    
    /// <summary>
    /// The identity rotation (0, 0, 0, 1).
    /// </summary>
    public static QuaternionDouble Identity => new(0.0, 0.0, 0.0, 1.0);
    
    /// <summary>
    /// A quaternion with all components zero.  Not a valid rotation, and not a safe "invalid"
    /// marker either: <see cref="Vector3Double.Transform"/> returns its input unchanged for
    /// it, so it silently acts like the identity. Use <see cref="Invalid"/> for that purpose.
    /// </summary>
    public static QuaternionDouble Zero => default;
    
    /// <summary>
    /// The sentinel for "no valid rotation": all four components NaN.  NaN propagates through
    /// every operation, so any result computed from it is also NaN and visibly invalid.
    /// </summary>
    /// <remarks>
    /// Test with <see cref="IsValidRotation"/>, not with <c>==</c>: <c>NaN == NaN</c> is false,
    /// so <c>q == Invalid</c> is never true.
    /// </remarks>
    public static QuaternionDouble Invalid => new(double.NaN, double.NaN, double.NaN, double.NaN);
    
    /// <summary>
    /// Allowed deviation of |q|² from 1 for a quaternion to count as a rotation.  Generous
    /// enough for values parsed from text or narrowed from single precision.
    /// </summary>
    public const double RotationTolerance = 1e-6;
    
    /// <summary>
    /// True when this is exactly the identity quaternion.
    /// </summary>
    public bool IsIdentity => this == Identity;
    
    /// <summary>
    /// True when this is a usable rotation: all components finite and |q|² within
    /// <see cref="RotationTolerance"/> of 1. False for <see cref="Invalid"/> and <see cref="Zero"/>.
    /// </summary>
    /// <remarks>
    /// The single comparison covers every bad case: NaN fails any comparison, and an infinite
    /// component makes |q|^2 infinite.
    /// </remarks>
    public bool IsValidRotation => Math.Abs(LengthSquared() - 1.0) <= RotationTolerance;
    
    /// <summary>
    /// The vector part (X, Y, Z).
    /// </summary>
    public Vector3Double VectorPart => new(X, Y, Z);
    
    // ------------------------------------------------------------------
    // Operators
    // ------------------------------------------------------------------
    
    /// <summary>
    /// The Hamilton product.  As a rotation, <c>a * b</c> applies.
    /// </summary>
    public static QuaternionDouble operator *(QuaternionDouble a, QuaternionDouble b) =>
        new(
            a.W * b.X + a.X * b.W + a.Y * b.Z - a.Z * b.Y,
            a.W * b.Y - a.X * b.Z + a.Y * b.W + a.Z * b.X,
            a.W * b.Z + a.X * b.Y - a.Y * b.X + a.Z * b.W,
            a.W * b.W - a.X * b.X - a.Y * b.Y - a.Z * b.Z);
    
    /// <summary>
    /// Multiplies each component by a scalar.
    /// </summary>
    public static QuaternionDouble operator *(QuaternionDouble q, double s) =>
        new(q.X * s, q.Y * s, q.Z * s, q.W * s);
    
    /// <summary>
    /// Multiplies each component by a scalar.
    /// </summary>
    public static QuaternionDouble operator *(double s, QuaternionDouble q) =>
        q * s;
    
    /// <summary>
    /// Adds two quaternions component-wise.
    /// </summary>
    public static QuaternionDouble operator +(QuaternionDouble a, QuaternionDouble b) =>
        new(a.X + b.X, a.Y + b.Y, a.Z + b.Z, a.W + b.W);
    
    /// <summary>
    /// Subtracts <paramref name="a"/> from <paramref name="b"/> component-wise.
    /// </summary>
    public static QuaternionDouble operator -(QuaternionDouble a, QuaternionDouble b) =>
        new(a.X - b.X, a.Y - b.Y, a.Z - b.Z, a.W - b.W);
    
    /// <summary>
    /// Negates each component.  Represents the same rotation.
    /// </summary>
    public static QuaternionDouble operator -(QuaternionDouble q) =>
        new(-q.X, -q.Y, -q.Z, -q.W);
    
    /// <summary>
    /// Exact component-wise comparison using <c>==</c> (NaN is never equal).
    /// </summary>
    public static bool operator ==(QuaternionDouble a, QuaternionDouble b) =>
        a.X == b.X && a.Y == b.Y && a.Z == b.Z && a.W == b.W;
    
    /// <summary>
    /// Negation of <c>==</c>.
    /// </summary>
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
    
    /// <summary>
    /// The length (norm) of the quaternion.  Returns 1 for a valid rotation.
    /// </summary>
    /// <returns></returns>
    public double Length() => Math.Sqrt(LengthSquared());
    
    /// <summary>
    /// The squared length of the quaternion.
    /// </summary>
    /// <returns></returns>
    public double LengthSquared() => Dot(this, this);
    
    /// <summary>
    /// Converts to roll, pitch and yaw (radians) in the URDF convention, the inverse of
    /// <see cref="CreateFromRpy"/>.  Assumes a unit quaternion.
    /// </summary>
    public (double Roll, double Pitch, double Yaw) ToRpy()
    {
        double roll = Math.Atan2(2.0 * (W * X + Y * Z), 1.0 - 2.0 * (X * X + Y * Y));
        double sinPitch = Math.Clamp(2.0 * (W * Y - Z * X), -1.0, 1.0);
        double pitch = Math.Asin(sinPitch);
        double yaw = Math.Atan2(2.0 * (W * Z + X * Y), 1.0 - 2.0 * (Y * Y + Z * Z));
        return (roll, pitch, yaw);
    }
    
    /// <summary>
    /// Deconstructs into components, so <c>var (x, y, z, w) = q;</c> works.
    /// </summary>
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
    
    /// <summary>
    /// The four-component dot product.
    /// </summary>
    public static double Dot(QuaternionDouble left, QuaternionDouble right) =>
        left.X * right.X + left.Y * right.Y + left.Z * right.Z + left.W * right.W;
    
    /// <summary>
    /// Scales to unit length. A zero quaternion produces NaN components.
    /// </summary>
    public static QuaternionDouble Normalize(QuaternionDouble value) =>
        value * (1.0 / value.Length());
    
    /// <summary>
    /// Returns <paramref name="value"/> normalized if it is a valid rotation
    /// (see <see cref="IsValidRotation"/>); otherwise returns <see cref="Invalid"/>.
    /// </summary>
    /// <remarks>
    /// Use this to accept rotations from outside (URDF, calibration files, messages): values
    /// within tolerance have small rounding error removed, and anything further off is rejected
    /// rather than silently rescaled into a rotation it was never meant to be.
    /// </remarks>
    public static QuaternionDouble NormalizeOrInvalid(QuaternionDouble value) =>
        value.IsValidRotation ? Normalize(value) : Invalid;
    
    /// <summary>
    /// Negates the vector part.  For a unit quaternion this is the inverse rotation.
    /// </summary>
    public static QuaternionDouble Conjugate(QuaternionDouble value) =>
        new(-value.X, -value.Y, -value.Z, value.W);
    
    /// <summary>
    /// The multiplicative inverse, valid for any non-zero quaternion.
    /// For a unit quaternion, <see cref="Conjugate"/> gives the same result more cheaply.
    /// </summary>
    public static QuaternionDouble Inverse(QuaternionDouble value) =>
        Conjugate(value) * (1.0 / value.LengthSquared());
    
    /// <summary>
    /// Combines two rotations: <paramref name="first"/>, then <paramref name="second"/>.
    /// Returns <c>second * first</c>, matching <see cref="System.Numerics.Quaternion.Concatenate"/>.
    /// </summary>
    public static QuaternionDouble Concatenate(QuaternionDouble a, QuaternionDouble b) =>
        b * a;
    
    /// <summary>
    /// A rotation of <paramref name="angle"/> radians about <paramref name="axis"/>.
    /// Assumes <paramref name="axis"/> is a unit vector, as System.Numerics does.
    /// </summary>
    public static QuaternionDouble CreateFromAxisAngle(Vector3Double axis, double angle)
    {
        double half = 0.5 * angle;
        return new QuaternionDouble(axis * Math.Sin(half), Math.Cos(half));
    }
    
    /// <summary>
    /// Spherical linear interpolation along the shortest path. <paramref name="t"/> = 0
    /// returns <paramref name="from"/>; <paramref name="t"/> = 1 returns <paramref name="to"/>
    /// (or <c>-to</c>, the same rotation).  Assumes unit quaternions.
    /// </summary>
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
    
    /// <summary>
    /// A rotation from URDF roll, pitch and yaw (radians): roll about X, then pitch about Y,
    /// then yaw about Z, all about the fixed parent axes.  Equivalent to
    /// R = Rz(yaw) * Ry(pitch) * Rx(roll).
    /// </summary>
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
    
    /// <summary>
    /// The exponential map: converts a rotation vector (axis x angle, in radians)
    /// to a unit quaternion.
    /// </summary>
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
    
    /// <summary>
    /// The logarithmic map: converts a unit quaternion to a rotation vector
    /// (axis x angle, in radians). Always returns the shorter rotation, with angle in [0, π].
    /// </summary>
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
    
    /// <summary>
    /// Exact component-wise equality using <see cref="double.Equals(double)"/> (NaN equals NaN).
    /// </summary>
    public bool Equals(QuaternionDouble other) =>
        X.Equals(other.X) && Y.Equals(other.Y) && Z.Equals(other.Z) && W.Equals(other.W);
    
    /// <inheritdoc/>
    public override bool Equals(object? obj) =>
        obj is QuaternionDouble other && Equals(other);
    
    /// <inheritdoc/>
    public override int GetHashCode() => HashCode.Combine(X, Y, Z, W);
    
    /// <summary>
    /// Formats as {X:... Y:... Z:... W:...} using the current culture, like <see cref="System.Numerics.Quaternion"/>.
    /// </summary>
    public override string ToString() => ToString("G", CultureInfo.CurrentCulture);
    
    /// <summary>
    /// Formats each component with <paramref name="format"/> using the current culture.
    /// </summary>
    public string ToString(string? format) => ToString(format, CultureInfo.CurrentCulture);
    
    /// <summary>
    /// Formats each component with <paramref name="format"/> and <paramref name="formatProvider"/>.
    /// </summary>
    public string ToString(string? format, IFormatProvider? formatProvider) =>
        "{X:" + X.ToString(format, formatProvider) +
        " Y:" + Y.ToString(format, formatProvider) +
        " Z:" + Z.ToString(format, formatProvider) +
        " W:" + W.ToString(format, formatProvider) + "}";
}
