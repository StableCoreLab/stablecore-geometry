#pragma once

#include <array>
#include <cstddef>

#include "Export/GeometryExport.h"
#include "Types/Geometry3d/SCGeometryTypes3d.h"
#include "Types/Geometry3d/SCPlane.h"

namespace Geometry
{
    struct SCFiniteOrthographicQueryVolumeResult3d;

    class GEOMETRY_API SCConvexPolyhedron3d
    {
    public:
        using VertexArray = std::array<SCPoint3d, 8>;
        using PlaneArray = std::array<SCPlane, 6>;
        using Edge = std::array<std::size_t, 2>;
        using EdgeArray = std::array<Edge, 12>;

        SCConvexPolyhedron3d() = default;

        [[nodiscard]] bool IsValid(const SCGeometryTolerance3d& tolerance = {}) const;
        [[nodiscard]] const VertexArray& Vertices() const noexcept { return vertices_; }
        [[nodiscard]] const PlaneArray& Planes() const noexcept { return planes_; }
        [[nodiscard]] const EdgeArray& Edges() const noexcept { return edges_; }
        [[nodiscard]] std::size_t VertexCount() const noexcept { return vertices_.size(); }
        [[nodiscard]] std::size_t PlaneCount() const noexcept { return planes_.size(); }
        [[nodiscard]] std::size_t EdgeCount() const noexcept { return edges_.size(); }

    private:
        SCConvexPolyhedron3d(VertexArray vertices, PlaneArray planes) noexcept;

        VertexArray vertices_{};
        PlaneArray planes_{};
        EdgeArray edges_{{Edge{0, 1}, Edge{1, 2}, Edge{2, 3}, Edge{3, 0},
                         Edge{4, 5}, Edge{5, 6}, Edge{6, 7}, Edge{7, 4},
                         Edge{0, 4}, Edge{1, 5}, Edge{2, 6}, Edge{3, 7}}};

        friend struct SCFiniteOrthographicQueryVolumeResult3d;
        friend GEOMETRY_API SCFiniteOrthographicQueryVolumeResult3d BuildFiniteOrthographicQueryVolumeWithStatus(
            const std::array<SCPoint3d, 8>&, const SCGeometryTolerance3d&);
    };
}
