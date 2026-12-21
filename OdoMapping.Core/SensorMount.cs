using OdoMapping.Core.Numerics;

namespace OdoMapping.Core;

public sealed record SensorMount
{
    private const double UnitTolerance = 1e-6;
    
    private readonly string _linkName = "";
    private readonly QuaternionDouble _nominalRotation = QuaternionDouble.Identity;
    private readonly QuaternionDouble _calibrationDelta = QuaternionDouble.Identity;
    
    public SensorMount(string linkName, Vector3Double position, QuaternionDouble nominalRotation)
        : this(linkName, position, nominalRotation, QuaternionDouble.Identity)
    {
    }
    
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
    
    public string LinkName
    {
        get => _linkName;
        init => _linkName = string.IsNullOrWhiteSpace(value)
            ? throw new ArgumentException("Link name must not be empty.", nameof(LinkName))
            : value;
    }
    
    public Vector3Double Position { get; init; }
    
    public QuaternionDouble NominalRotation
    {
        get => _nominalRotation;
        init => _nominalRotation = RequireUnit(value, nameof(NominalRotation));
    }
    
    public QuaternionDouble CalibrationDelta
    {
        get => _calibrationDelta;
        init => _calibrationDelta = RequireUnit(value, nameof(CalibrationDelta));
    }
    
    public QuaternionDouble Rotation => _calibrationDelta * _nominalRotation;
    
    public double CalibrationDeltaAngle => QuaternionDouble.Log(_calibrationDelta).Length();
    
    public Vector3Double ToBody(Vector3Double sensorVector) =>
        Vector3Double.Transform(sensorVector, Rotation);
    
    public Vector3Double ToSensor(Vector3Double bodyVector) =>
        Vector3Double.Transform(bodyVector, QuaternionDouble.Conjugate(Rotation));
    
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
