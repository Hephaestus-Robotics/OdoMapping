using OdoMapping.Core.Numerics;

namespace OdoMapping.Core;

/// <summary>
/// Where a sensor sits on the robot and how it is oriented, relative to <c>base_link</c>.
/// </summary>
public sealed record SensorMount
{
    private const double UnitTolerance = 1e-6;
    
    private readonly string _linkName = "";
    private readonly QuaternionDouble _nominalRotation = QuaternionDouble.Identity;
    private readonly QuaternionDouble _calibrationDelta = QuaternionDouble.Identity;
    
    /// <summary>
    /// Creates a mount from URDF values, with no calibration correction.
    /// </summary>
    public SensorMount(string linkName, Vector3Double position, QuaternionDouble nominalRotation)
        : this(linkName, position, nominalRotation, QuaternionDouble.Identity)
    {
    }
    
    /// <summary>
    /// Creates a mount from URDF values and a calibration correction.
    /// </summary>
    public SensorMount(
        string linkName,
        Vector3Double position,
        QuaternionDouble nominalRotation,
        QuaternionDouble calibrationDelta)
    {
        LinkName = linkName;
        Position = position;
        NominalRotation = nominalRotation;
        CalibrationDelta = calibrationDelta;
    }
    
    /// <summary>
    /// The sensor's URDF link name, for example <c>imu_left_link</c> or <c>lidar_link</c>.
    /// </summary>
    /// <returns>Link name if valid or "unnamed" if null or whitespace.</returns>
    public string LinkName
    {
        get => _linkName;
        init => _linkName = string.IsNullOrWhiteSpace(value)
            ? "unnamed"
            : value;
    }
    
    /// <summary>
    /// The sensor's origin in the <c>base_link</c> frame, in meters.  Used as-is from the URDF,
    /// since lever arms are the least observable parameters online.
    /// </summary>
    public Vector3Double Position { get; init; }
    
    /// <summary>
    /// The sensor's rotation relative to <c>base_link</c>, from the URDF.
    /// </summary>
    public QuaternionDouble NominalRotation
    {
        get => _nominalRotation;
        init => _nominalRotation = RequireUnit(value, nameof(NominalRotation));
    }
    
    /// <summary>
    /// The calibration correction, applied in the body frame after <see cref="NominalRotation"/>.
    /// <see cref="QuaternionDouble.Identity"/> when uncalibrated.
    /// </summary>
    public QuaternionDouble CalibrationDelta
    {
        get => _calibrationDelta;
        init => _calibrationDelta = RequireUnit(value, nameof(CalibrationDelta));
    }
    
    /// <summary>
    /// The effective rotation from the sensor frame to <c>base_link</c>:
    /// <c>CalibrationDelta * NominalRotation</c>.
    /// </summary>
    public QuaternionDouble Rotation => _calibrationDelta * _nominalRotation;
    
    /// <summary>
    /// The size of the calibration correction, in radians.  A large value suggests a URDF
    /// error or a mounting problem and is worth flagging.
    /// </summary>
    public double CalibrationDeltaAngle => QuaternionDouble.Log(_calibrationDelta).Length();
    
    /// <summary>
    /// Rotates a vector measured in the sensor's frame into the <c>base_link</c> frame.
    /// </summary>
    public Vector3Double ToBody(Vector3Double sensorVector) =>
        Vector3Double.Transform(sensorVector, Rotation);
    
    /// <summary>
    /// Rotates a vector from the <c>base_link</c> frame into the sensor's frame.
    /// The inverse of <see cref="ToBody"/>; useful for predicting what a sensor should read.
    /// </summary>
    public Vector3Double ToSensor(Vector3Double bodyVector) =>
        Vector3Double.Transform(bodyVector, QuaternionDouble.Conjugate(Rotation));
    
    /// <summary>
    /// Checks that a quaternion is a valid rotation.
    /// </summary>
    private static QuaternionDouble RequireUnit(QuaternionDouble value, string propertyName)
    {
        double lengthSquared = value.LengthSquared();
        
        // Written so that NaN fails the check (any comparison with NaN is false).
        if (!(Math.Abs(lengthSquared - 1.0) <= UnitTolerance))
        {
            throw new ArgumentException(
                $"{propertyName} must be a unit quaternion; its squared length is {lengthSquared}.",
                propertyName);
        }
        
        return QuaternionDouble.Normalize(value);
    }
}
