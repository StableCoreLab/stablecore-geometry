#pragma once

#if defined(SCGEOMETRY_ENABLE_TEST_ACCESS)

#include <cstddef>
#include <vector>

#include "Geometry3d/TriangleMesh.h"

namespace Geometry::Detail
{
    enum class PairedMeshTrianglePairTestState
    {
        SeparatedOrExpectedContact,
        UnexpectedContact,
        Unknown
    };

    // Internal test seam for exercising exact triangle-pair classifications directly.
    GEOMETRY_API PairedMeshTrianglePairTestState ClassifyPairedMeshTrianglePairForTest(
        const std::vector<SCPoint3d>& vertices,
        const TriangleMesh::TriangleIndices& first,
        const TriangleMesh::TriangleIndices& second,
        std::size_t maxWork = 1'000'000);
}

#endif
