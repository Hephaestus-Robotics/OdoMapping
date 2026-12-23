namespace OdoMapping.Core;

/// <summary>
/// Problems found when a <see cref="SensorMount"/> was created or changed.
/// A flags enum, because more than one input can be bad at once.
/// </summary>
[Flags]
public enum MountValidation
{
    /// <summary>
    /// No problems; the mount is usable.
    /// </summary>
    Valid = 0,
    
    /// <summary>
    /// <see cref="SensorMount.LinkName"/> was null, empty, or whitespace.
    /// </summary>
    EmptyLinkName = 1 << 0,
    
    /// <summary>
    /// <see cref="SensorMount.Position"/> had a NaN or infinite component.
    /// </summary>
    NonFinitePosition = 1 << 1,
    
    /// <summary>
    /// <see cref="SensorMount.NominalRotation"/> was not a unit quaternion and was replaced by
    /// <see cref="QuaternionDouble.Invalid"/>.  The sensor should be treated as failed.
    /// </summary>
    NominalRotationNotUnit = 1 << 2,
    
    /// <summary>
    /// <see cref="SensorMount.CalibrationDelta"/> was not a unit quaternion and was replaced by
    /// <see cref="QuaternionDouble.Invalid"/>.  Falling back to the nominal rotation
    /// (<c>mount with { CalibrationDelta = QuaternionDouble.Identity }</c>) is reasonable.
    /// </summary>
    CalibrationDeltaNotUnit = 1 << 3,
}
