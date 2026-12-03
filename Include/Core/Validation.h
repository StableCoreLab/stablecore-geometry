#pragma once

#include "Export/GeometryExport.h"
#include "Core/CadGeometryTypes.h"
#include "Types/Geometry3d/SCArcSegment3d.h"
#include "Types/Geometry3d/SCTransform3d.h"
#include <cstddef>
#include "Types/Geometry3d/SCGeometryTypes3d.h"
#include "Geometry2d/SCPolygon2d.h"
#include "Geometry2d/SCArcSegment2d.h"
#include "Geometry2d/SCPolyline2d.h"
#include "Support/Epsilon.h"

namespace Geometry
{
    class SCBrepBody;
    class SCAffineConic3d;
    class SCNurbsCurve3d;
    class PolyhedronBody;
    class TriangleMesh;
    struct SCPolyhedronSection3d;

    enum class SCPolygonValidationIssue2d
    {
        None,
        TooFewPoints,
        NotClosed,
        InvalidOrientation,
        SelfIntersection,
        InvalidTolerance
    };

    struct GEOMETRY_API SCPolygonValidation2d
    {
        bool valid{false};
        SCPolygonValidationIssue2d issue{SCPolygonValidationIssue2d::None};
    };

    enum class SCMeshValidationIssue3d
    {
        None,
        InvalidVertex,
        InvalidIndex,
        DuplicateIndex,
        DegenerateTriangle,
        InvalidTolerance
    };

    struct GEOMETRY_API SCMeshValidation3d
    {
        bool valid{false};
        SCMeshValidationIssue3d issue{SCMeshValidationIssue3d::None};
        std::size_t elementIndex{0};
    };

    enum class SCPolyhedronValidationIssue3d
    {
        None,
        EmptyBody,
        InvalidFace,
        InvalidTolerance
    };

    struct GEOMETRY_API SCPolyhedronValidation3d
    {
        bool valid{false};
        SCPolyhedronValidationIssue3d issue{SCPolyhedronValidationIssue3d::None};
        std::size_t faceIndex{0};
    };

    enum class SCBrepValidationIssue3d
    {
        None,
        EmptyBody,
        InvalidVertex,
        InvalidEdge,
        InvalidShell,
        InvalidFaceAdjacency,
        InvalidTolerance
    };

    struct GEOMETRY_API SCBrepValidation3d
    {
        bool valid{false};
        SCBrepValidationIssue3d issue{SCBrepValidationIssue3d::None};
        std::size_t elementIndex{0};
    };

    enum class SCSectionValidationIssue3d
    {
        None,
        InvalidSectionState,
        InvalidBasis,
        InvalidSegment,
        InvalidContour,
        InvalidPolygon,
        InvalidTolerance
    };

    struct GEOMETRY_API SCSectionValidation3d
    {
        bool valid{false};
        SCSectionValidationIssue3d issue{SCSectionValidationIssue3d::None};
        std::size_t elementIndex{0};
    };

    [[nodiscard]] GEOMETRY_API SCCadGeometryValidationResult ValidateCadGeometry(
        const SCPoint2d&, const SCCadGeometryTolerance&);
    [[nodiscard]] GEOMETRY_API SCCadGeometryValidationResult ValidateCadGeometry(
        const SCVector2d&, const SCCadGeometryTolerance&);
    [[nodiscard]] GEOMETRY_API SCCadGeometryValidationResult ValidateCadGeometry(
        const SCArcSegment2d&, const SCCadGeometryTolerance&);
    [[nodiscard]] GEOMETRY_API SCCadGeometryValidationResult ValidateCadGeometry(
        const SCPoint3d&, const SCCadGeometryTolerance&);
    [[nodiscard]] GEOMETRY_API SCCadGeometryValidationResult ValidateCadGeometry(
        const SCVector3d&, const SCCadGeometryTolerance&);
    [[nodiscard]] GEOMETRY_API SCCadGeometryValidationResult ValidateCadGeometry(
        const SCTransform3d&, const SCCadGeometryTolerance&);
    [[nodiscard]] GEOMETRY_API SCCadGeometryValidationResult ValidateCadGeometry(
        const SCArcSegment3d&, const SCCadGeometryTolerance&);
    [[nodiscard]] GEOMETRY_API SCCadGeometryValidationResult ValidateCadGeometry(
        const SCAffineConic3d&, const SCCadGeometryTolerance&);
    [[nodiscard]] GEOMETRY_API SCCadGeometryValidationResult ValidateCadGeometry(
        const SCNurbsCurve3d&, const SCCadGeometryTolerance&);

    [[nodiscard]] GEOMETRY_API bool HasSelfIntersection(const SCPolyline2d& ring, double eps = Geometry::kDefaultEpsilon);
    [[nodiscard]] GEOMETRY_API SCPolygonValidation2d Validate(const SCPolyline2d& ring,
                                                            double eps = Geometry::kDefaultEpsilon);
    [[nodiscard]] GEOMETRY_API SCPolygonValidation2d Validate(const SCPolygon2d& polygon,
                                                            double eps = Geometry::kDefaultEpsilon);
    [[nodiscard]] GEOMETRY_API SCMeshValidation3d Validate(const TriangleMesh& mesh,
                                                         double eps = Geometry::kDefaultEpsilon);
    [[nodiscard]] GEOMETRY_API SCPolyhedronValidation3d Validate(const PolyhedronBody& body,
                                                               double eps = Geometry::kDefaultEpsilon);
    [[nodiscard]] GEOMETRY_API SCBrepValidation3d Validate(const SCBrepBody& body,
                                                         const SCGeometryTolerance3d& tolerance = {});
    [[nodiscard]] GEOMETRY_API SCSectionValidation3d Validate(const SCPolyhedronSection3d& section,
                                                            double eps = Geometry::kDefaultEpsilon);
}  // namespace Geometry


