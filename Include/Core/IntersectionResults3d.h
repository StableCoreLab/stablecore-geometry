#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "Export/GeometryExport.h"
#include "Types/Geometry2d/SCPoint2.h"
#include "Types/Geometry3d/SCLine3d.h"
#include "Types/Geometry3d/SCIntervald.h"
#include "Types/Geometry3d/SCPoint3.h"

namespace Geometry
{
    struct GEOMETRY_API SCLinePlaneIntersection3d
    {
        bool intersects{false};
        bool isParallel{false};
        bool liesOnPlane{false};
        double parameter{0.0};
        SCPoint3d point{};

        [[nodiscard]] bool IsValid() const
        {
            return !intersects || (point.IsValid() && std::isfinite(parameter));
        }
    };

    struct GEOMETRY_API SCLineSurfaceIntersection3d
    {
        bool intersects{false};
        bool isParallel{false};
        bool liesOnSurface{false};
        double lineParameter{0.0};
        double u{0.0};
        double v{0.0};
        SCPoint3d point{};

        [[nodiscard]] bool IsValid() const
        {
            return !intersects ||
                   (point.IsValid() && std::isfinite(lineParameter) && std::isfinite(u) && std::isfinite(v));
        }
    };

    struct GEOMETRY_API SCLineBrepFaceIntersection3d
    {
        bool intersects{false};
        bool onBoundary{false};
        double lineParameter{0.0};
        double u{0.0};
        double v{0.0};
        SCPoint3d point{};

        [[nodiscard]] bool IsValid() const
        {
            return !intersects ||
                   (point.IsValid() && std::isfinite(lineParameter) && std::isfinite(u) && std::isfinite(v));
        }
    };

    struct GEOMETRY_API SCLineBrepBodyIntersection3d
    {
        bool intersects{false};
        std::vector<std::size_t> faceIndices{};
        std::vector<SCLineBrepFaceIntersection3d> hits{};

        [[nodiscard]] bool IsValid() const
        {
            if (!intersects)
            {
                return true;
            }

            if (hits.empty() || faceIndices.size() != hits.size())
            {
                return false;
            }

            for (const SCLineBrepFaceIntersection3d& hit : hits)
            {
                if (!hit.intersects || !hit.IsValid())
                {
                    return false;
                }
            }
            return true;
        }
    };

    struct GEOMETRY_API SCLineBrepEdgeIntersection3d
    {
        bool intersects{false};
        double lineParameter{0.0};
        double edgeParameter{0.0};
        SCPoint3d point{};

        [[nodiscard]] bool IsValid() const
        {
            return !intersects || (point.IsValid() && std::isfinite(lineParameter) && std::isfinite(edgeParameter));
        }
    };

    struct GEOMETRY_API SCLineBrepVertexIntersection3d
    {
        bool intersects{false};
        double lineParameter{0.0};
        SCPoint3d point{};

        [[nodiscard]] bool IsValid() const
        {
            return !intersects || (point.IsValid() && std::isfinite(lineParameter));
        }
    };

    enum class SCCurveIntersectionKind : std::uint8_t
    {
        Point,
        Tangent
    };

    struct GEOMETRY_API SCCurveCurveIntersection3d
    {
        double firstParameter{0.0};
        double secondParameter{0.0};
        SCPoint3d firstPoint{};
        SCPoint3d secondPoint{};
        SCPoint3d point{};
        SCCurveIntersectionKind kind{SCCurveIntersectionKind::Point};
        double residual{0.0};
        double residualBound{0.0};
        bool residualValid{false};
        bool residualBoundValid{false};

        [[nodiscard]] bool IsValid() const
        {
            return std::isfinite(firstParameter) && std::isfinite(secondParameter) &&
                   firstPoint.IsValid() && secondPoint.IsValid() && point.IsValid() &&
                   std::isfinite(residual) && residual >= 0.0 && residualValid &&
                   std::isfinite(residualBound) && residualBound >= 0.0 && residualBoundValid;
        }
    };

    struct GEOMETRY_API SCCurveCurveOverlap3d
    {
        SCIntervald firstParameterRange{};
        SCIntervald secondParameterRange{};
        SCPoint3d firstStartPoint{};
        SCPoint3d firstEndPoint{};
        SCPoint3d secondStartPoint{};
        SCPoint3d secondEndPoint{};
        bool reverseParameterization{false};
        double residualBound{0.0};
        bool residualBoundValid{false};

        [[nodiscard]] bool IsValid() const
        {
            return firstParameterRange.IsValid() && secondParameterRange.IsValid() &&
                   firstStartPoint.IsValid() && firstEndPoint.IsValid() &&
                   secondStartPoint.IsValid() && secondEndPoint.IsValid() &&
                   std::isfinite(residualBound) && residualBound >= 0.0 && residualBoundValid;
        }
    };

    struct GEOMETRY_API SCLineCurveIntersection3d
    {
        bool intersects{false};
        double lineParameter{0.0};
        double curveParameter{0.0};
        SCPoint3d point{};

        [[nodiscard]] bool IsValid() const
        {
            return !intersects || (point.IsValid() && std::isfinite(lineParameter) && std::isfinite(curveParameter));
        }
    };

    struct GEOMETRY_API SCLineCurveOnSurfaceIntersection3d
    {
        bool intersects{false};
        std::size_t segmentIndex{0};
        double segmentParameter{0.0};
        double lineParameter{0.0};
        SCPoint2d uv{};
        SCPoint3d point{};

        [[nodiscard]] bool IsValid() const
        {
            return !intersects ||
                   (point.IsValid() && uv.IsValid() && std::isfinite(segmentParameter) && std::isfinite(lineParameter));
        }
    };

    struct GEOMETRY_API SCLinePolyhedronFaceIntersection3d
    {
        bool intersects{false};
        bool onBoundary{false};
        double lineParameter{0.0};
        double u{0.0};
        double v{0.0};
        SCPoint3d point{};

        [[nodiscard]] bool IsValid() const
        {
            return !intersects ||
                   (point.IsValid() && std::isfinite(lineParameter) && std::isfinite(u) && std::isfinite(v));
        }
    };

    struct GEOMETRY_API SCLinePolyhedronBodyIntersection3d
    {
        bool intersects{false};
        std::vector<std::size_t> faceIndices{};
        std::vector<SCLinePolyhedronFaceIntersection3d> hits{};

        [[nodiscard]] bool IsValid() const
        {
            if (!intersects)
            {
                return true;
            }

            if (hits.empty() || faceIndices.size() != hits.size())
            {
                return false;
            }

            for (const SCLinePolyhedronFaceIntersection3d& hit : hits)
            {
                if (!hit.intersects || !hit.IsValid())
                {
                    return false;
                }
            }
            return true;
        }
    };

    struct GEOMETRY_API SCLineTriangleMeshIntersection3d
    {
        bool intersects{false};
        std::vector<std::size_t> triangleIndices{};
        std::vector<double> lineParameters{};
        std::vector<SCPoint3d> points{};

        [[nodiscard]] bool IsValid() const
        {
            if (!intersects)
            {
                return true;
            }

            if (points.empty() || triangleIndices.size() != lineParameters.size() ||
                lineParameters.size() != points.size())
            {
                return false;
            }

            for (std::size_t i = 0; i < points.size(); ++i)
            {
                if (!points[i].IsValid() || !std::isfinite(lineParameters[i]))
                {
                    return false;
                }
            }
            return true;
        }
    };

    struct GEOMETRY_API SCPlaneCurveIntersection3d
    {
        bool intersects{false};
        double curveParameter{0.0};
        SCPoint3d point{};

        [[nodiscard]] bool IsValid() const
        {
            return !intersects || (point.IsValid() && std::isfinite(curveParameter));
        }
    };

    struct GEOMETRY_API SCPlaneCurveOnSurfaceIntersection3d
    {
        bool intersects{false};
        std::size_t segmentIndex{0};
        double segmentParameter{0.0};
        SCPoint2d uv{};
        SCPoint3d point{};

        [[nodiscard]] bool IsValid() const
        {
            return !intersects || (point.IsValid() && uv.IsValid() && std::isfinite(segmentParameter));
        }
    };

    struct GEOMETRY_API SCPlaneBrepEdgeIntersection3d
    {
        bool intersects{false};
        double edgeParameter{0.0};
        SCPoint3d point{};

        [[nodiscard]] bool IsValid() const
        {
            return !intersects || (point.IsValid() && std::isfinite(edgeParameter));
        }
    };

    struct GEOMETRY_API SCPlaneBrepVertexIntersection3d
    {
        bool intersects{false};
        SCPoint3d point{};

        [[nodiscard]] bool IsValid() const
        {
            return !intersects || point.IsValid();
        }
    };

    struct GEOMETRY_API SCPlanePlaneIntersection3d
    {
        bool intersects{false};
        bool isParallel{false};
        bool isCoincident{false};
        SCLine3d line{};

        [[nodiscard]] bool IsValid() const
        {
            return !intersects || line.IsValid();
        }
    };

}  // namespace Geometry
