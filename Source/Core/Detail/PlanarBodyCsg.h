#pragma once

#include <string>
#include <vector>

#include "Brep/SCBrepBody.h"
#include "Types/Geometry3d/SCGeometryTypes3d.h"

namespace Geometry::Detail
{
    enum class PlanarBodyCsgOperation3d
    {
        Union,
        Intersection,
        Difference
    };

    struct PlanarBodyCsgResult3d
    {
        bool success{false};
        bool producedEmptyResult{false};
        std::vector<SCBrepBody> bodies{};
        std::string diagnostic{};
    };

    [[nodiscard]] PlanarBodyCsgResult3d RunPlanarBodyCsg3d(const SCBrepBody& first,
                                                            const SCBrepBody& second,
                                                            PlanarBodyCsgOperation3d operation,
                                                            const SCGeometryTolerance3d& tolerance);
}
