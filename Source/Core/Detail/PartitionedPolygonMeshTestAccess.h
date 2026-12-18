#pragma once

#if defined(SCGEOMETRY_ENABLE_TEST_ACCESS)

#include <cstddef>

#include "Core/PartitionedPolygonMesh3d.h"

namespace Geometry::Detail
{
    // 测试专用入口：验证构造器完成拼接后的最终网格校验与体积失败映射。
    GEOMETRY_API SCPartitionedPolygonMeshResult3d ValidatePartitionedMeshForTest(
        const TriangleMesh& mesh, double distanceEpsilon, std::size_t maxWork = 1'000'000);
    GEOMETRY_API SCPartitionedPolygonMeshResult3d ValidatePartitionedMeshVolumeForTest(
        const TriangleMesh& mesh, std::size_t maxWork = 1'000'000);
}

#endif
