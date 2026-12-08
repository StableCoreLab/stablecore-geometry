#include "Brep/SCConvexPolyhedron3d.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace Geometry
{
    SCConvexPolyhedron3d::SCConvexPolyhedron3d(VertexArray vertices, PlaneArray planes) noexcept
        : vertices_(vertices), planes_(planes)
    {
    }

    bool SCConvexPolyhedron3d::IsValid(const SCGeometryTolerance3d& tolerance) const
    {
        if (!tolerance.IsValid()) return false;
        for (const SCPoint3d& vertex : vertices_)
        {
            if (!vertex.IsValid()) return false;
        }
        for (const SCPlane& plane : planes_)
        {
            if (!plane.IsValid(0.0)) return false;
            const double length = plane.normal.Length();
            if (!std::isfinite(length) || std::abs(length - 1.0) > 64.0 * std::numeric_limits<double>::epsilon()) return false;
        }
        for (const SCPoint3d& vertex : vertices_)
        {
            for (const SCPlane& plane : planes_)
            {
                const double distance = plane.SignedDistanceTo(vertex, 0.0);
                if (!std::isfinite(distance) || distance > tolerance.distanceEpsilon) return false;
            }
        }
        return true;
    }
}
