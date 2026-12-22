#pragma once

#include <string>
#include <vector>

#include "Brep/SCBrepBody.h"
#include "Brep/PolyhedronBody.h"
#include "Export/GeometryExport.h"
#include "Types/Geometry3d/SCGeometryTypes3d.h"

namespace Geometry
{
    enum class BodyBooleanIssue3d
    {
        None,
        InvalidInput,
        UnsupportedOperation,
        NumericalUncertainty
    };

    // These are supported input configurations, not a promise of general B-rep CSG.
    struct GEOMETRY_API BodyBooleanCapabilities3d
    {
        bool equivalentClosedBodies{true};
        bool boundsDisjointClosedBodies{true};
        bool axisAlignedBoxIntersection{true};
        bool nonCoplanarConvexPolyhedralIntersection{true};
        bool axisAlignedBoxUnion{true};
        bool axisAlignedBoxDifferenceWhenSingleBoxOrEmpty{true};
        bool generalBrepCsg{false};
        bool coplanarSupportPlaneOperations{true};
        bool nonPlanarSupportSurfaces{false};
        bool nonConvexBodies{false};
        bool multiShellBodies{false};
        bool curvedBoundaries{false};
        bool generalUnion{false};
        bool generalDifference{false};
        bool generalIntersection{false};
    };

    [[nodiscard]] GEOMETRY_API BodyBooleanCapabilities3d GetBodyBooleanCapabilities3d();

    struct GEOMETRY_API BodyBooleanOptions3d
    {
        SCGeometryTolerance3d tolerance{};
        bool operateOnShells{false};
        [[deprecated("This option has no effect and is retained for source compatibility.")]]
        bool preserveInputOrientation{true};
    };

    struct GEOMETRY_API BodyBooleanResult3d
    {
        BodyBooleanIssue3d issue{BodyBooleanIssue3d::None};
        SCBrepBody body{};
        std::vector<SCBrepBody> bodies{};
        bool producedEmptyResult{false};
        std::string message{};

        [[nodiscard]] bool IsSuccess() const
        {
            return issue == BodyBooleanIssue3d::None &&
                   (body.FaceCount() > 0 || !bodies.empty() || producedEmptyResult);
        }
    };

    [[nodiscard]] GEOMETRY_API BodyBooleanResult3d IntersectBodies(const SCBrepBody& first,
                                                                   const SCBrepBody& second,
                                                                   BodyBooleanOptions3d options = {});

    [[nodiscard]] GEOMETRY_API BodyBooleanResult3d UnionBodies(const SCBrepBody& first,
                                                               const SCBrepBody& second,
                                                               BodyBooleanOptions3d options = {});

    [[nodiscard]] GEOMETRY_API BodyBooleanResult3d DifferenceBodies(const SCBrepBody& first,
                                                                    const SCBrepBody& second,
                                                                    BodyBooleanOptions3d options = {});

    [[nodiscard]] GEOMETRY_API BodyBooleanResult3d IntersectBodies(const PolyhedronBody& first,
                                                                   const PolyhedronBody& second,
                                                                   BodyBooleanOptions3d options = {});

    [[nodiscard]] GEOMETRY_API BodyBooleanResult3d UnionBodies(const PolyhedronBody& first,
                                                               const PolyhedronBody& second,
                                                               BodyBooleanOptions3d options = {});

    [[nodiscard]] GEOMETRY_API BodyBooleanResult3d DifferenceBodies(const PolyhedronBody& first,
                                                                    const PolyhedronBody& second,
                                                                    BodyBooleanOptions3d options = {});
}  // namespace Geometry
