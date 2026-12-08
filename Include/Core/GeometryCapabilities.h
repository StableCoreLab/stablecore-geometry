#pragma once

#include <cstdint>

#include "Export/GeometryExport.h"

namespace Geometry
{
    struct GEOMETRY_API SCGeometryCapabilities
    {
        std::uint32_t algorithmVersion{1};
        bool axisAngleRotation{false};
        bool finiteOrthographicQueryVolume{false};
        bool triangleMeshConvexVolumeRelation{false};
    };

    [[nodiscard]] GEOMETRY_API SCGeometryCapabilities GetGeometryCapabilities();
}
