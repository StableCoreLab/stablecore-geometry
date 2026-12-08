#include "Core/GeometryCapabilities.h"

namespace Geometry
{
    SCGeometryCapabilities GetGeometryCapabilities()
    {
        SCGeometryCapabilities result{};
        result.algorithmVersion = 2;
        result.axisAngleRotation = true;
        result.finiteOrthographicQueryVolume = true;
        result.triangleMeshConvexVolumeRelation = true;
        return result;
    }
}
