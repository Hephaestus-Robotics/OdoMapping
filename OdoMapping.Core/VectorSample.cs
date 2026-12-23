using OdoMapping.Core.Numerics;

namespace OdoMapping.Core;

public readonly record struct VectorSample(Timestamp Stamp, string FrameId, Vector3Double Value);
