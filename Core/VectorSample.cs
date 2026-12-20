using Core.Numerics;

namespace Core;

public readonly record struct VectorSample(Timestamp Stamp, string FrameId, Vector3Double Value);
