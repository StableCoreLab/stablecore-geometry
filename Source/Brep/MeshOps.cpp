#include "Brep/MeshOps.h"
#include "MeshOpsBudget.h"

#include <algorithm>
#include <array>
#include <cstddef>
#include <deque>
#include <functional>
#include <limits>
#include <unordered_map>

#include "../Detail/TriangleEdges3d.h"

namespace Geometry
{
    namespace
    {
        constexpr std::size_t kNoTriangle = std::size_t(-1);

        struct EdgeRecord
        {
            std::vector<std::size_t> triangleIndices{};
            std::vector<std::size_t> edgeIndices{};
            std::vector<std::array<std::size_t, 2>> directedEdges{};
        };

        struct EdgeKey
        {
            std::size_t first{0};
            std::size_t second{0};

            [[nodiscard]] bool operator==(const EdgeKey& other) const = default;
        };

        struct EdgeKeyHash
        {
            [[nodiscard]] std::size_t operator()(const EdgeKey& key) const
            {
                const std::size_t firstHash = std::hash<std::size_t>{}(key.first);
                const std::size_t secondHash = std::hash<std::size_t>{}(key.second);
                return firstHash ^ (secondHash + 0x9e3779b9U + (firstHash << 6U) + (firstHash >> 2U));
            }
        };

        [[nodiscard]] EdgeKey MakeUndirectedEdgeKey(std::size_t first, std::size_t second)
        {
            return EdgeKey{std::min(first, second), std::max(first, second)};
        }

        [[nodiscard]] std::unordered_map<EdgeKey, EdgeRecord, EdgeKeyHash> BuildEdgeRecords(const TriangleMesh& mesh)
        {
            std::unordered_map<EdgeKey, EdgeRecord, EdgeKeyHash> edgeRecords;
            edgeRecords.reserve(mesh.TriangleCount() * 3);
            for (std::size_t triangleIndex = 0; triangleIndex < mesh.TriangleCount(); ++triangleIndex)
            {
                const auto edges = Detail::TriangleEdges3d(mesh.TriangleIndicesAt(triangleIndex));
                for (std::size_t edgeIndex = 0; edgeIndex < edges.size(); ++edgeIndex)
                {
                    const EdgeKey key = MakeUndirectedEdgeKey(edges[edgeIndex][0], edges[edgeIndex][1]);
                    EdgeRecord& record = edgeRecords[key];
                    record.triangleIndices.push_back(triangleIndex);
                    record.edgeIndices.push_back(edgeIndex);
                    record.directedEdges.push_back(edges[edgeIndex]);
                }
            }
            return edgeRecords;
        }

        [[nodiscard]] bool HasOppositeOrientation(const EdgeRecord& record)
        {
            if (record.directedEdges.size() != 2)
            {
                return false;
            }

            return record.directedEdges[0][0] == record.directedEdges[1][1] &&
                   record.directedEdges[0][1] == record.directedEdges[1][0];
        }
    }  // namespace

    SCVector3d TriangleNormal(const TriangleMesh& mesh, std::size_t triangleIndex, double eps)
    {
        if (!mesh.IsValid(eps) || triangleIndex >= mesh.TriangleCount())
        {
            return {};
        }

        const SCTriangle3d triangle = mesh.TriangleAt(triangleIndex);
        const SCVector3d normal = triangle.Normal();
        const double length = normal.Length();
        if (length <= eps)
        {
            return {};
        }

        return normal / length;
    }

    std::vector<SCVector3d> ComputeTriangleNormals(const TriangleMesh& mesh, double eps)
    {
        std::vector<SCVector3d> normals;
        normals.reserve(mesh.TriangleCount());
        for (std::size_t i = 0; i < mesh.TriangleCount(); ++i)
        {
            normals.push_back(TriangleNormal(mesh, i, eps));
        }
        return normals;
    }

    SCVector3d VertexNormal(const TriangleMesh& mesh, std::size_t vertexIndex, double eps)
    {
        if (!mesh.IsValid(eps) || vertexIndex >= mesh.VertexCount())
        {
            return {};
        }

        SCVector3d accumulated{};
        for (std::size_t i = 0; i < mesh.TriangleCount(); ++i)
        {
            const TriangleMesh::TriangleIndices tri = mesh.TriangleIndicesAt(i);
            if (tri[0] != vertexIndex && tri[1] != vertexIndex && tri[2] != vertexIndex)
            {
                continue;
            }

            accumulated = accumulated + mesh.TriangleAt(i).Normal();
        }

        const double length = accumulated.Length();
        if (length <= eps)
        {
            return {};
        }

        return accumulated / length;
    }

    std::vector<SCVector3d> ComputeVertexNormals(const TriangleMesh& mesh, double eps)
    {
        std::vector<SCVector3d> normals;
        normals.reserve(mesh.VertexCount());
        for (std::size_t i = 0; i < mesh.VertexCount(); ++i)
        {
            normals.push_back(VertexNormal(mesh, i, eps));
        }
        return normals;
    }

    std::vector<MeshTriangleAdjacency3d> ComputeTriangleAdjacency(const TriangleMesh& mesh)
    {
        return ComputeTriangleAdjacency(mesh, Geometry::kDefaultEpsilon);
    }

    std::vector<MeshTriangleAdjacency3d> ComputeTriangleAdjacency(const TriangleMesh& mesh, double eps)
    {
        std::vector<MeshTriangleAdjacency3d> adjacency(mesh.TriangleCount());
        if (!mesh.IsValid(eps))
        {
            return adjacency;
        }

        const auto edgeRecords = BuildEdgeRecords(mesh);
        for (const auto& [key, record] : edgeRecords)
        {
            (void)key;
            if (record.triangleIndices.size() != 2)
            {
                continue;
            }

            const std::size_t firstTriangle = record.triangleIndices[0];
            const std::size_t secondTriangle = record.triangleIndices[1];
            const std::size_t firstEdge = record.edgeIndices[0];
            const std::size_t secondEdge = record.edgeIndices[1];
            adjacency[firstTriangle].adjacentTriangles[firstEdge] = secondTriangle;
            adjacency[secondTriangle].adjacentTriangles[secondEdge] = firstTriangle;
        }

        return adjacency;
    }

    MeshTriangleAdjacency3d TriangleAdjacency(const TriangleMesh& mesh, std::size_t triangleIndex)
    {
        return TriangleAdjacency(mesh, triangleIndex, Geometry::kDefaultEpsilon);
    }

    MeshTriangleAdjacency3d TriangleAdjacency(const TriangleMesh& mesh, std::size_t triangleIndex, double eps)
    {
        if (triangleIndex >= mesh.TriangleCount())
        {
            return {};
        }

        return ComputeTriangleAdjacency(mesh, eps).at(triangleIndex);
    }

    std::vector<MeshBoundaryEdge3d> ExtractBoundaryEdges(const TriangleMesh& mesh)
    {
        return ExtractBoundaryEdges(mesh, Geometry::kDefaultEpsilon);
    }

    std::vector<MeshBoundaryEdge3d> ExtractBoundaryEdges(const TriangleMesh& mesh, double eps)
    {
        std::vector<MeshBoundaryEdge3d> boundaryEdges;
        if (!mesh.IsValid(eps))
        {
            return boundaryEdges;
        }

        const auto edgeRecords = BuildEdgeRecords(mesh);
        boundaryEdges.reserve(mesh.TriangleCount());
        for (const auto& [key, record] : edgeRecords)
        {
            (void)key;
            if (record.triangleIndices.size() != 1 || record.edgeIndices.size() != 1)
            {
                continue;
            }

            const std::size_t triangleIndex = record.triangleIndices[0];
            const std::size_t edgeIndex = record.edgeIndices[0];
            const auto edges = Detail::TriangleEdges3d(mesh.TriangleIndicesAt(triangleIndex));
            boundaryEdges.push_back(MeshBoundaryEdge3d{triangleIndex, edgeIndex, edges[edgeIndex]});
        }

        return boundaryEdges;
    }

    bool IsClosedTriangleMesh(const TriangleMesh& mesh)
    {
        return IsClosedTriangleMesh(mesh, Geometry::kDefaultEpsilon);
    }

    bool IsClosedTriangleMesh(const TriangleMesh& mesh, double eps)
    {
        return mesh.IsValid(eps) && ExtractBoundaryEdges(mesh, eps).empty();
    }

    std::vector<MeshBoundaryLoop3d> ExtractBoundaryLoops(const TriangleMesh& mesh)
    {
        return ExtractBoundaryLoops(mesh, Geometry::kDefaultEpsilon);
    }

    std::vector<MeshBoundaryLoop3d> ExtractBoundaryLoops(const TriangleMesh& mesh, double eps)
    {
        std::vector<MeshBoundaryLoop3d> loops;
        const auto boundaryEdges = ExtractBoundaryEdges(mesh, eps);
        if (boundaryEdges.empty())
        {
            return loops;
        }

        std::unordered_map<std::size_t, std::vector<std::size_t>> outgoingEdges;
        outgoingEdges.reserve(boundaryEdges.size());
        std::unordered_map<std::size_t, std::size_t> incomingCount;
        incomingCount.reserve(boundaryEdges.size());
        for (std::size_t i = 0; i < boundaryEdges.size(); ++i)
        {
            outgoingEdges[boundaryEdges[i].vertexIndices[0]].push_back(i);
            ++incomingCount[boundaryEdges[i].vertexIndices[1]];
            incomingCount.try_emplace(boundaryEdges[i].vertexIndices[0], 0);
        }

        std::vector<bool> visited(boundaryEdges.size(), false);
        std::size_t visitedCount = 0;
        auto nextUnusedOutgoing = [&](std::size_t vertex) -> std::size_t {
            const auto it = outgoingEdges.find(vertex);
            if (it == outgoingEdges.end())
            {
                return kNoTriangle;
            }

            for (std::size_t edgeIndex : it->second)
            {
                if (!visited[edgeIndex])
                {
                    return edgeIndex;
                }
            }

            return kNoTriangle;
        };

        while (visitedCount < boundaryEdges.size())
        {
            std::size_t seedEdge = kNoTriangle;
            for (std::size_t i = 0; i < boundaryEdges.size(); ++i)
            {
                if (visited[i])
                {
                    continue;
                }

                if (incomingCount[boundaryEdges[i].vertexIndices[0]] == 0)
                {
                    seedEdge = i;
                    break;
                }

                if (seedEdge == kNoTriangle)
                {
                    seedEdge = i;
                }
            }

            if (seedEdge == kNoTriangle)
            {
                break;
            }

            MeshBoundaryLoop3d loop;
            std::size_t currentEdge = seedEdge;
            const std::size_t startVertex = boundaryEdges[currentEdge].vertexIndices[0];
            loop.vertexIndices.push_back(startVertex);
            while (currentEdge != kNoTriangle && !visited[currentEdge])
            {
                visited[currentEdge] = true;
                ++visitedCount;

                const auto& edge = boundaryEdges[currentEdge];
                const std::size_t nextVertex = edge.vertexIndices[1];
                if (loop.vertexIndices.empty() || loop.vertexIndices.back() != nextVertex)
                {
                    loop.vertexIndices.push_back(nextVertex);
                }

                const std::size_t candidate = nextUnusedOutgoing(nextVertex);
                if (candidate == kNoTriangle)
                {
                    currentEdge = kNoTriangle;
                    break;
                }

                if (boundaryEdges[candidate].vertexIndices[1] == startVertex)
                {
                    visited[candidate] = true;
                    ++visitedCount;
                    loop.closed = true;
                    currentEdge = kNoTriangle;
                    break;
                }

                currentEdge = candidate;
            }

            if (loop.closed && !loop.vertexIndices.empty() && loop.vertexIndices.back() == startVertex)
            {
                loop.vertexIndices.pop_back();
            }

            if (loop.IsValid())
            {
                loops.push_back(std::move(loop));
            }
        }

        return loops;
    }

    std::vector<MeshNonManifoldEdge3d> ExtractNonManifoldEdges(const TriangleMesh& mesh)
    {
        return ExtractNonManifoldEdges(mesh, Geometry::kDefaultEpsilon);
    }

    std::vector<MeshNonManifoldEdge3d> ExtractNonManifoldEdges(const TriangleMesh& mesh, double eps)
    {
        std::vector<MeshNonManifoldEdge3d> nonManifoldEdges;
        if (!mesh.IsValid(eps))
        {
            return nonManifoldEdges;
        }

        const auto edgeRecords = BuildEdgeRecords(mesh);
        for (const auto& [key, record] : edgeRecords)
        {
            if (record.triangleIndices.size() <= 2)
            {
                continue;
            }

            nonManifoldEdges.push_back(MeshNonManifoldEdge3d{{key.first, key.second}, record.triangleIndices});
        }

        return nonManifoldEdges;
    }

    bool IsManifoldTriangleMesh(const TriangleMesh& mesh)
    {
        return IsManifoldTriangleMesh(mesh, Geometry::kDefaultEpsilon);
    }

    bool IsManifoldTriangleMesh(const TriangleMesh& mesh, double eps)
    {
        return mesh.IsValid(eps) && ExtractNonManifoldEdges(mesh, eps).empty();
    }

    std::vector<std::vector<std::size_t>> ComputeTriangleConnectedComponents(const TriangleMesh& mesh)
    {
        return ComputeTriangleConnectedComponents(mesh, Geometry::kDefaultEpsilon);
    }

    std::vector<std::vector<std::size_t>> ComputeTriangleConnectedComponents(const TriangleMesh& mesh, double eps)
    {
        std::vector<std::vector<std::size_t>> components;
        if (!mesh.IsValid(eps))
        {
            return components;
        }

        const auto edgeRecords = BuildEdgeRecords(mesh);
        std::vector<std::vector<std::size_t>> neighbors(mesh.TriangleCount());
        for (const auto& [key, record] : edgeRecords)
        {
            (void)key;
            for (std::size_t i = 0; i < record.triangleIndices.size(); ++i)
            {
                for (std::size_t j = i + 1; j < record.triangleIndices.size(); ++j)
                {
                    neighbors[record.triangleIndices[i]].push_back(record.triangleIndices[j]);
                    neighbors[record.triangleIndices[j]].push_back(record.triangleIndices[i]);
                }
            }
        }

        std::vector<bool> visited(mesh.TriangleCount(), false);
        for (std::size_t seed = 0; seed < mesh.TriangleCount(); ++seed)
        {
            if (visited[seed])
            {
                continue;
            }

            std::vector<std::size_t> component;
            std::deque<std::size_t> queue{seed};
            visited[seed] = true;
            while (!queue.empty())
            {
                const std::size_t triangleIndex = queue.front();
                queue.pop_front();
                component.push_back(triangleIndex);

                for (std::size_t neighbor : neighbors[triangleIndex])
                {
                    if (visited[neighbor])
                    {
                        continue;
                    }

                    visited[neighbor] = true;
                    queue.push_back(neighbor);
                }
            }

            components.push_back(std::move(component));
        }

        return components;
    }

    bool IsConsistentlyOrientedTriangleMesh(const TriangleMesh& mesh)
    {
        return IsConsistentlyOrientedTriangleMesh(mesh, Geometry::kDefaultEpsilon);
    }

    bool IsConsistentlyOrientedTriangleMesh(const TriangleMesh& mesh, double eps)
    {
        if (!mesh.IsValid(eps))
        {
            return false;
        }

        const auto edgeRecords = BuildEdgeRecords(mesh);
        for (const auto& [key, record] : edgeRecords)
        {
            (void)key;
            if (record.triangleIndices.size() <= 1)
            {
                continue;
            }

            if (record.triangleIndices.size() != 2 || !HasOppositeOrientation(record))
            {
                return false;
            }
        }

        return true;
    }

    std::vector<MeshShell3d> ComputeMeshShells(const TriangleMesh& mesh)
    {
        return ComputeMeshShells(mesh, Geometry::kDefaultEpsilon);
    }

    namespace Detail
    {
        BudgetedMeshTopologyState ValidateClosedOrientedConnectedMeshWithBudget(
            const TriangleMesh& mesh, GeometryWorkBudget& budget)
        {
            struct EdgeUse
            {
                std::size_t first{};
                std::size_t second{};
                std::size_t triangle{};
                bool forward{};
            };
            const auto charge = [&](std::size_t units = 1) { return budget.Consume(units); };
            const auto& triangles = mesh.Triangles();
            std::vector<EdgeUse> edges;
            if (triangles.size() > std::numeric_limits<std::size_t>::max() / 3)
                return BudgetedMeshTopologyState::Invalid;
            edges.reserve(triangles.size() * 3);
            for (std::size_t ti = 0; ti < triangles.size(); ++ti)
            {
                const auto& tri = triangles[ti];
                for (std::size_t ei = 0; ei < 3; ++ei)
                {
                    if (!charge()) return BudgetedMeshTopologyState::BudgetExceeded;
                    const std::size_t a = tri[ei];
                    const std::size_t b = tri[(ei + 1) % 3];
                    edges.push_back({std::min(a, b), std::max(a, b), ti, a < b});
                }
            }
            const auto less = [](const EdgeUse& a, const EdgeUse& b) {
                if (a.first != b.first) return a.first < b.first;
                if (a.second != b.second) return a.second < b.second;
                if (a.triangle != b.triangle) return a.triangle < b.triangle;
                return a.forward < b.forward;
            };
            std::vector<EdgeUse> temporary(edges.size());
            for (std::size_t width = 1; width < edges.size();)
            {
                for (std::size_t begin = 0; begin < edges.size();)
                {
                    const std::size_t middle = begin + std::min(width, edges.size() - begin);
                    const std::size_t end = middle + std::min(width, edges.size() - middle);
                    std::size_t left = begin, right = middle, out = begin;
                    while (left < middle || right < end)
                    {
                        if (!charge()) return BudgetedMeshTopologyState::BudgetExceeded;
                        const bool takeLeft = right == end || (left < middle && less(edges[left], edges[right]));
                        if (takeLeft) temporary[out++] = edges[left++];
                        else temporary[out++] = edges[right++];
                    }
                    begin = end;
                }
                edges.swap(temporary);
                if (width > edges.size() / 2) break;
                width *= 2;
            }

            std::vector<std::vector<std::size_t>> neighbors(triangles.size());
            for (std::size_t i = 0; i < edges.size();)
            {
                if (!charge()) return BudgetedMeshTopologyState::BudgetExceeded;
                std::size_t end = i + 1;
                while (end < edges.size() && edges[end].first == edges[i].first &&
                       edges[end].second == edges[i].second)
                {
                    if (!charge()) return BudgetedMeshTopologyState::BudgetExceeded;
                    ++end;
                }
                if (end - i != 2 || edges[i].triangle == edges[i + 1].triangle ||
                    edges[i].forward == edges[i + 1].forward)
                    return BudgetedMeshTopologyState::Invalid;
                if (!charge()) return BudgetedMeshTopologyState::BudgetExceeded;
                neighbors[edges[i].triangle].push_back(edges[i + 1].triangle);
                if (!charge()) return BudgetedMeshTopologyState::BudgetExceeded;
                neighbors[edges[i + 1].triangle].push_back(edges[i].triangle);
                i = end;
            }

            if (triangles.empty()) return BudgetedMeshTopologyState::Invalid;
            std::vector<std::vector<std::array<std::size_t, 2>>> vertexLinks(mesh.VertexCount());
            std::vector<bool> referenced(mesh.VertexCount(), false);
            for (const auto& tri : triangles)
            {
                for (std::size_t corner = 0; corner < 3; ++corner)
                {
                    if (!charge()) return BudgetedMeshTopologyState::BudgetExceeded;
                    const std::size_t vertex = tri[corner];
                    if (vertex >= mesh.VertexCount()) return BudgetedMeshTopologyState::Invalid;
                    referenced[vertex] = true;
                    vertexLinks[vertex].push_back({tri[(corner + 1) % 3], tri[(corner + 2) % 3]});
                }
            }
            for (std::size_t vertex = 0; vertex < vertexLinks.size(); ++vertex)
            {
                if (!referenced[vertex] || vertexLinks[vertex].empty())
                    return BudgetedMeshTopologyState::Invalid;
                std::vector<std::size_t> linkNeighbors;
                for (const auto& linkEdge : vertexLinks[vertex])
                {
                    if (!charge(2)) return BudgetedMeshTopologyState::BudgetExceeded;
                    linkNeighbors.push_back(linkEdge[0]);
                    linkNeighbors.push_back(linkEdge[1]);
                }
                for (std::size_t i = 1; i < linkNeighbors.size(); ++i)
                {
                    const std::size_t value = linkNeighbors[i];
                    std::size_t position = i;
                    while (position > 0)
                    {
                        if (!charge()) return BudgetedMeshTopologyState::BudgetExceeded;
                        if (linkNeighbors[position - 1] <= value) break;
                        if (!charge()) return BudgetedMeshTopologyState::BudgetExceeded;
                        linkNeighbors[position] = linkNeighbors[position - 1];
                        --position;
                    }
                    linkNeighbors[position] = value;
                }
                for (std::size_t i = 0; i < linkNeighbors.size();)
                {
                    if (!charge()) return BudgetedMeshTopologyState::BudgetExceeded;
                    std::size_t end = i + 1;
                    while (end < linkNeighbors.size() && linkNeighbors[end] == linkNeighbors[i])
                    {
                        if (!charge()) return BudgetedMeshTopologyState::BudgetExceeded;
                        ++end;
                    }
                    if (end - i != 2) return BudgetedMeshTopologyState::Invalid;
                    i = end;
                }
                std::vector<std::size_t> linkStack{vertexLinks[vertex].front()[0]};
                std::vector<std::size_t> linkVisited;
                while (!linkStack.empty())
                {
                    if (!charge()) return BudgetedMeshTopologyState::BudgetExceeded;
                    const std::size_t current = linkStack.back();
                    linkStack.pop_back();
                    bool wasVisited = false;
                    for (const std::size_t seen : linkVisited)
                    {
                        if (!charge()) return BudgetedMeshTopologyState::BudgetExceeded;
                        if (seen == current) { wasVisited = true; break; }
                    }
                    if (wasVisited) continue;
                    linkVisited.push_back(current);
                    for (const auto& linkEdge : vertexLinks[vertex])
                    {
                        if (!charge()) return BudgetedMeshTopologyState::BudgetExceeded;
                        if (linkEdge[0] == current) linkStack.push_back(linkEdge[1]);
                        else if (linkEdge[1] == current) linkStack.push_back(linkEdge[0]);
                    }
                }
                if (linkVisited.size() * 2 != linkNeighbors.size())
                    return BudgetedMeshTopologyState::Invalid;
            }
            std::vector<bool> visited(triangles.size(), false);
            std::vector<std::size_t> stack;
            stack.reserve(triangles.size());
            if (!charge()) return BudgetedMeshTopologyState::BudgetExceeded;
            visited[0] = true;
            stack.push_back(0);
            std::size_t visitedCount = 0;
            while (!stack.empty())
            {
                if (!charge()) return BudgetedMeshTopologyState::BudgetExceeded;
                const std::size_t current = stack.back();
                stack.pop_back();
                ++visitedCount;
                for (const std::size_t adjacent : neighbors[current])
                {
                    if (!charge()) return BudgetedMeshTopologyState::BudgetExceeded;
                    if (!visited[adjacent])
                    {
                        visited[adjacent] = true;
                        stack.push_back(adjacent);
                    }
                }
            }
            return visitedCount == triangles.size() ? BudgetedMeshTopologyState::Valid
                                                    : BudgetedMeshTopologyState::Disconnected;
        }
    }

    std::vector<MeshShell3d> ComputeMeshShells(const TriangleMesh& mesh, double eps)
    {
        std::vector<MeshShell3d> shells;
        if (!mesh.IsValid(eps))
        {
            return shells;
        }

        const auto components = ComputeTriangleConnectedComponents(mesh, eps);
        if (components.empty())
        {
            return shells;
        }

        std::vector<std::size_t> componentByTriangle(mesh.TriangleCount(), kNoTriangle);
        shells.reserve(components.size());
        for (std::size_t componentIndex = 0; componentIndex < components.size(); ++componentIndex)
        {
            MeshShell3d shell;
            shell.triangleIndices = components[componentIndex];
            shell.closed = true;
            shell.manifold = true;
            shell.consistentlyOriented = true;
            for (std::size_t triangleIndex : components[componentIndex])
            {
                componentByTriangle[triangleIndex] = componentIndex;
            }
            shells.push_back(std::move(shell));
        }

        const auto edgeRecords = BuildEdgeRecords(mesh);
        for (const auto& [key, record] : edgeRecords)
        {
            (void)key;
            if (record.triangleIndices.empty())
            {
                continue;
            }

            const std::size_t shellIndex = componentByTriangle[record.triangleIndices.front()];
            MeshShell3d& shell = shells[shellIndex];
            if (record.triangleIndices.size() == 1)
            {
                shell.closed = false;
                continue;
            }

            if (record.triangleIndices.size() != 2)
            {
                shell.manifold = false;
                shell.consistentlyOriented = false;
                continue;
            }

            if (!HasOppositeOrientation(record))
            {
                shell.consistentlyOriented = false;
            }
        }

        return shells;
    }
}  // namespace Geometry
