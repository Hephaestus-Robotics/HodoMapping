using HodoMapping.Core.Numerics;

namespace HodoMapping.Core;

public readonly record struct VectorSample(Timestamp Stamp, string FrameId, Vector3Double Value);
