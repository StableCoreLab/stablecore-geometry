# SCGeometry 补充 FindSharedEdges 等 2D 折线拓扑能力实施文档

**版本**：v1.16  
**日期**：2026-12-02  
**状态**：待实施（开发前审查修订）  
**依据**：`D:\code\stablecore\Quantity\Docs\设计\SCGeometry补充FindSharedEdges需求.md`  
**关联**：筏板边坡与变截面交互建模

---

## 1. 实施目标

在 SCGeometry 中补充三项面向二维折线的公共能力：

1. `FindSharedEdges`：查找两条折线之间所有正长度公共区间，并返回两侧边索引和方向关系。
2. `HitTestNearestSegment`：查找点到折线的最近线段、最近点和距离。
3. `InsertVertexOnEdge`：按边索引在线段边界上插入顶点，返回重建后的折线。

本轮只实现几何库职责。筏板标高差、变截面类型、`EdgeInfo` 和交互命令状态仍由 Quantity 业务层负责。

实现遵循以下约束：

- 使用现有 `SCPolyline2d`、`SCLineSegment2d`、`IntersectAll`、`ProjectPointToSegment` 和 `SCPolyline2d` 顶点构造能力；为避免平方距离溢出，允许在新增源文件内增加不导出的私有投影辅助，不新增公共投影 API。
- 不修改原始折线对象。
- 不新增第三方依赖，不改变现有模块分层。
- 一期只对直线段公共边查找和按边插点提供完整保证；弧线段按需求约定处理。
- 所有新公共符号使用 `GEOMETRY_API`。

---

## 2. 现状与落点

### 2.1 可复用的现有能力

| 现有能力 | 现有位置 | 本次用途 |
|---|---|---|
| `SCPolyline2d` 按顶点构造 | `Include/Geometry2d/SCPolyline2d.h` | 重建插点后的直线折线 |
| `VertexAt`、`SegmentAt`、`SegmentCount` | `SCPolyline2d` | 遍历和按索引定位边 |
| `SCPolyline2d::HasNonLineSegments` | `SCPolyline2d` | FindSharedEdges、InsertVertexOnEdge 的一期能力门禁 |
| `IntersectAll(ISCSegment2d, ISCSegment2d)` | `Core/Intersection.h` | 获取线段重叠区间，避免重复实现线段相交 |
| `ProjectPointToSegment` | `Core/Projection.h` | 常规投影分派；私有辅助只补充溢出安全的投影点、参数和一阶距离 |
| `InsertPoint` 的折线重建逻辑 | `Core/Editing.h/.cpp` | 参考线段拆分和闭合折线顶点顺序 |
| `IsParallel`、`ClassifyParallelSegmentProjection` | `Core/Relation.h` | `IsParallel` 执行需求约定的角度预筛选，分类器执行独立的投影区间关系判断；不复制实现 |

### 2.2 新增文件

新增一个独立的公共模块，作为折线级聚合门面，避免调用方分别组合 `Intersection.h`、`Projection.h` 和 `Editing.h`。该门面只编排已有基础算法；仅在 `PolylineTopology2d.cpp` 内为本模块的溢出安全结果抽取保留私有辅助，不扩展通用公共算法：

| 文件 | 作用 |
|---|---|
| `Include/Core/PolylineTopology2d.h` | 公共结果类型和三个 API 声明 |
| `Source/Core/PolylineTopology2d.cpp` | 参数校验、公共边查找、最近边查询和按边插点实现 |
| `UnitTests/Capabilities/Core/TestPolylineTopology2d.cpp` | 能力测试和边界测试 |

同步更新：

- 根 `CMakeLists.txt` 的公开头文件清单和源码清单；
- `UnitTests/CMakeLists.txt` 的能力测试清单；
- `Include/Geometry.h` 的统一公开头入口；
- `docs/使用/使用说明.md`：开发完成后补充三个 API 的调用注意事项、容差边界、失败结果和使用限制。

不新增 `SCPolyline2d` 的顶点修改接口，也不新增 `RebuildPolylineFromVertices` 公共 API。现有 `SCPolyline2d(std::vector<SCPoint2d>, SCPolylineClosure)` 构造函数已经覆盖一期直线折线重建，需求中的内部重建能力由该构造函数满足，避免扩大 `SCPolyline2d` 的 ABI 和职责。

---

## 3. 公共 API 设计

### 3.1 公共边结果

在 `Include/Core/PolylineTopology2d.h` 中定义：

```cpp
#pragma once

#include <cstddef>
#include <vector>

#include "Export/GeometryExport.h"
#include "Geometry2d/SCPolyline2d.h"
#include "Types/Geometry2d/SCPoint2.h"

namespace Geometry
{
    struct GEOMETRY_API SCSharedEdgeSpan2d
    {
        std::size_t aEdgeIndex{0};
        std::size_t bEdgeIndex{0};
        SCPoint2d startPoint{};
        SCPoint2d endPoint{};
        double length{0.0};
        bool aDirectionAligned{true};
        bool bDirectionAligned{true};
    };

    struct GEOMETRY_API SCSharedEdgeResult2d
    {
        bool valid{false};
        std::vector<SCSharedEdgeSpan2d> spans{};
        double epsUsed{0.0};
    };

    [[nodiscard]] GEOMETRY_API SCSharedEdgeResult2d FindSharedEdges(
        const SCPolyline2d& polylineA,
        const SCPolyline2d& polylineB,
        double eps = Geometry::kDefaultEpsilon);
}
```

`SCSharedEdgeQueryInput` 只作为需求文档中的输入描述，不在本轮公开。当前 API 只有一个容差参数，使用直接参数可以保持与现有 Core 函数一致，并减少公共结构的 ABI 负担。

### 3.2 最近线段结果

```cpp
namespace Geometry
{
    struct GEOMETRY_API SCPolylineHitResult2d
    {
        bool hit{false};
        std::size_t segmentIndex{0};
        SCPoint2d nearestPoint{};
        double distance{0.0};
    };

    [[nodiscard]] GEOMETRY_API SCPolylineHitResult2d HitTestNearestSegment(
        const SCPoint2d& queryPoint,
        const SCPolyline2d& polyline,
        double eps = Geometry::kDefaultEpsilon);

    [[nodiscard]] GEOMETRY_API SCPolylineHitResult2d HitTestNearestSegment(
        const SCPoint2d& queryPoint,
        const SCPolyline2d& polyline,
        double maxDistance,
        double eps);
}
```

两个重载共用同一内部实现。第一个重载表示不设置最大命中距离；第二个重载在得到最近结果后执行距离门限判断，命中条件统一为 `distance <= maxDistance`，包括 `maxDistance == 0.0` 时的零距离命中。本实施文档的该边界定义作为本次开发的最终实现契约；开发完成后，使用文档必须说明该边界和 `maxDistance` 的合法范围。

### 3.3 按边插入顶点

```cpp
namespace Geometry
{
    [[nodiscard]] GEOMETRY_API SCPolyline2d InsertVertexOnEdge(
        const SCPolyline2d& polyline,
        std::size_t edgeIndex,
        const SCPoint2d& insertPoint,
        double eps = Geometry::kDefaultEpsilon);
}
```

失败返回默认构造的空折线，使用 `IsValid() == false` 表示失败。当插入点与目标边端点距离不大于 `eps` 时返回原折线的值副本，不重复生成顶点。为保证重建结果的有效性，本实施文档将端点距离边界统一定义为“距离不大于 `eps`”，并将其作为本次开发的最终实现契约；开发完成后，使用文档必须说明该边界。

---

## 4. 统一输入和失败规则

### 4.1 容差

三个 API 都要求 `eps` 满足：

```text
std::isfinite(eps) && eps > 0.0
```

不满足时：

- `FindSharedEdges` 返回 `valid=false`、空 `spans`、`epsUsed=0.0`；
- `HitTestNearestSegment` 返回 `hit=false`；
- `InsertVertexOnEdge` 返回无效空折线。

`FindSharedEdges` 的 `epsUsed` 规则统一为：只有完整通过输入校验并返回 `valid=true` 时记录实际使用的 `eps`；任何失败路径，包括输入结构无效、弧线以外的数值域预检失败、交点载荷非有限和公共边长度非有限，均返回 `valid=false`、空 `spans`、`epsUsed=0.0`。其他两个 API 的结果类型不携带 `epsUsed`。算法不自行放大、缩小或替换调用者容差。`FindSharedEdges` 使用调用者 `eps` 作为长度和坐标容差；角度判断统一使用 `angleEps = min(eps, std::nextafter(std::numbers::pi_v<double> / 2.0, 0.0))`，`IsParallel` 直接使用 `angleEps`，`ClassifyParallelSegmentProjection` 使用 `min(sin(angleEps), std::nextafter(1.0, 0.0))` 作为单位方向叉积阈值，并继续使用原始 `eps` 作为投影区间容差。这样即使调用者传入大于或等于 `pi/2` 的 `eps`，两个平行性判断仍使用同一角度边界，且不把长度容差直接当作分类器的角度参数。

### 4.2 几何输入

- 点坐标必须有限；`FindSharedEdges` 还要求线段差分、长度、内积、叉积和交叠参数等查询中间值保持有限，无法满足该数值域时返回 `valid=false`。
- 折线段必须非空、连续并能在 `eps` 下通过有效性检查。
- `FindSharedEdges` 要求两条输入折线均为至少包含 3 个顶点的闭合折线；任一折线为开放折线，或闭合折线顶点数少于 3 时返回 `valid=false`。该门禁用于避免两个顶点的闭合折线生成两条反向但几何重合的边；需求文档仅作为背景依据，不作为本次开发的同步前置。`HitTestNearestSegment` 和 `InsertVertexOnEdge` 仍支持开放折线。
- 空折线、无段折线或结构无效的折线属于无效输入；`FindSharedEdges` 返回 `valid=false`，其余两个 API 返回无命中或无效折线。只含有效弧线段的折线不属于此类，按弧线段契约返回有效空结果。
- 结构损坏、含空段、非有限坐标或无法在给定容差下验证的折线，视为无效输入。
- 当前 `SCPolyline2d::IsValid(eps)` 要求每条直线段长度严格大于 `eps`；因此含有长度不超过 `eps` 直线段的输入在查询入口即为无效。公共边长度阈值只适用于已经通过该输入门禁的重叠区间。`InsertVertexOnEdge` 对距离目标端点不大于 `eps` 的插入请求直接返回原折线，避免重建出无效短段。
- `FindSharedEdges` 在输入结构、点坐标和各段均通过 `eps` 有效性检查后，遇到任一弧线段按一期契约返回 `valid=true`、空 `spans`；不将弧线近似成直线，也不混合返回部分线段结果。线段查询中若数值域预检失败，返回 `valid=false`，不把数值失败伪装成“无公共边”。
- `HitTestNearestSegment` 可以使用现有投影分派处理直线段和弧线段；其结果不改变 FindSharedEdges 和 InsertVertexOnEdge 的直线段范围。
- `InsertVertexOnEdge` 只接受全部为直线段的折线；包含弧线段时返回无效空折线。

### 4.3 结果有效性

`valid` 表示 FindSharedEdges 已完成输入校验和查询流程，不表示必须找到公共边。无公共边时应为：

```text
valid == true
spans.empty() == true
epsUsed == eps
```

所有 `valid=false` 结果均要求 `spans.empty() == true` 且 `epsUsed == 0.0`，包括输入校验失败和查询过程中的数值域失败。

`HitTestNearestSegment` 的 `hit` 表示是否找到满足输入条件的最近线段。无命中时不读取 `segmentIndex`、`nearestPoint` 和 `distance` 的业务含义。

---

## 5. FindSharedEdges 实施方案

### 5.1 查询范围

实现使用线段两两扫描，复杂度为 `O(N × M)`，其中 `N` 和 `M` 分别为两条折线的边数。筏板轮廓通常不超过几十条边，本轮不引入空间索引、异步任务或缓存状态。

公共边的定义是两个线段之间存在长度大于 `eps` 的重叠区间；共线关系沿用 `IntersectAll` 在 `eps` 下的近似判断，长度不大于 `eps` 的重叠区间视为零长度。为与现有 `ClassifyParallelSegmentProjection` 和 `IntersectAll` 的端点接触分类保持一致，本实施文档将公共边长度边界定义为“长度不大于 `eps`”时丢弃，并将其作为本次开发的最终实现契约；开发完成后，使用文档必须说明该边界：

- 单点相交不生成 span；
- 仅端点接触不生成 span；
- 不平行交叉不生成 span；
- 两条平行且在 `eps` 容差下不共线的线段不生成 span；
- 重叠长度 `<= eps` 的区间不生成 span。

### 5.2 计算步骤

1. 校验 `eps`。
2. 校验两条折线；若任一输入为空、开放、闭合顶点数少于 3 或无效，或线段数值域预检失败，返回无效结果。
3. 若两条折线均已通过结构、段有效性和数值域检查，且任一折线含弧线段，按一期契约返回有效空结果。
4. 遍历 `polylineA` 的每条边 `aEdge` 和 `polylineB` 的每条边 `bEdge`。
5. 通过 `SegmentAt` 获取段副本并确认段类型为 `Line`；段为空或类型不符时返回无效结果。
6. 对每个线段对先执行与 `IsParallel` 和 `ClassifyParallelSegmentProjection` 实际路径一致的前置检查：四个端点、两段方向差分、两段长度、单位方向、分类器投影值、角度/方向叉积和相关中间值均必须有限，且两段长度均大于 `eps`；检查失败立即清空结果并返回 `valid=false`。只有通过前置检查后，才调用 `IsParallel(aLine, bLine, angleEps)`；此时返回 `false` 仅表示正常不平行，应跳过当前边对。通过后使用 `ClassifyParallelSegmentProjection`，以与 `angleEps` 一致的单位方向叉积阈值和原始 `eps` 投影阈值确认两条线段的投影关系：`InvalidInput` 表示数值域或输入失败，立即清空结果并返回 `valid=false`；`NonParallel`、`NoPositiveLengthIntersection` 和 `EndpointTouch` 跳过当前边对；仅 `PositiveLengthIntersection` 继续后续步骤。调用 `IntersectAll` 前，仅预检其线段-线段路径实际会计算的值：`qp`（含溢出回退后的差分和 `offsetScale`）、两段长度、单位方向、`det`、`offsetCross`、平行/共线阈值、非平行分支的 `numeratorCross`、`t`、`u` 及 `pointAt` 插值结果；不额外引入当前实现没有计算的 `rr`、`ss`、`t0`、`t1` 等失败条件。当 `det == 0.0` 时必须同步复核现有回退分支：计算 `rawDet = Cross(r, s)` 和 `rawOffsetCross = Cross(qp, r)`；仅当 `rawDet` 有限且非零、`rawOffsetCross` 有限时切换为原始方向路径，并检查 `firstParameterScale`、`secondParameterScale`、回退后的 `parallelThreshold`、`collinearThreshold` 及后续 `numeratorCross`、`t`、`u` 等浮点值的有限性；同时确认布尔值 `useRawDirections` 与是否采用原始方向回退分支一致。回退条件不满足时保留现有零行列式路径，不因未采用的 `rawDet` 或 `rawOffsetCross` 单独新增失败。参与当前分支的浮点值任一非有限时立即返回 `valid=false`；`IntersectAll` 返回后继续检查重叠端点、参数和第二段参数。
7. 对通过分类且已通过数值域预检的线段调用现有 `IntersectAll(aLine, bLine, eps)`，遍历其返回的 `std::vector<SCSegmentIntersection2d>`：仅处理 `kind == SCIntersectionKind2d::Overlap` 且 `pointCount == 2`、包含两个有效端点和有限参数的结果；`Point` 等点交结果跳过。若 `kind == Overlap` 但 `pointCount != 2`，或任一返回结果中的端点、参数非有限，立即清空结果并返回 `valid=false`；全部结果均为空或仅为点交时，表示该边对没有正长度公共边，继续处理下一对边。
8. 计算两个端点之间的一阶距离。长度非有限时清空已累积结果并返回 `valid=false`；仅当长度有限且 `length <= eps` 时丢弃当前 span。
9. 保留两条输入边对应的重叠参数，再按统一方向规则写入 `startPoint`、`endPoint` 和方向标志。
10. 按稳定规则排序，返回结果。

不重新实现既有方案中的“扩展为无限直线再求交”。`IsParallel` 负责角度预筛选，`ClassifyParallelSegmentProjection` 负责投影区间关系，`IntersectAll` 负责有限线段重叠端点、参数和载荷提取。公共边实现接受 `IntersectAll` 在 `eps` 容差下认定的近似共线结果；长度不大于 `eps` 的结果统一丢弃。为区分“没有公共边”和“数值计算失败”，新增源文件中的私有数值域预检必须复用 `IntersectAll` 线段-线段路径的判定条件；分类器返回 `InvalidInput`、预检失败或任一返回载荷非有限时统一清空结果并返回 `valid=false`，只有通过预检且全部返回结果为空或为点交时才表示当前边对没有正长度公共边。

### 5.3 端点和方向规则

为了让两个方向标志具有稳定含义，输出区间采用确定的几何坐标方向，但不使用向量点积计算方向：

1. 先保留 `IntersectAll` 返回的两个端点及其在 A、B 边上的参数。
2. 比较两个端点的原始 `x` 值，较小者作为 `startPoint`；`x` 完全相等时比较原始 `y` 值，较小者作为 `startPoint`。不使用未定义的“接近相等”规则。
3. 另一个端点作为 `endPoint`。
4. 如果规范起点对应的 A 边参数小于规范终点参数，则 `aDirectionAligned=true`，否则为 `false`；B 边同理计算 `bDirectionAligned`。

方向判定只比较有限参数，不计算 `endPoint - startPoint` 或方向点积，避免极大坐标下的中间溢出。若端点或参数不是有限值，说明候选边对发生数值计算失败，立即清空已累积结果并返回 `valid=false`，不得仅丢弃当前 span。方向只描述公共区间相对于两条输入边的顺序，不修改任何输入折线。

### 5.4 结果排序和重复处理

`spans` 按以下键升序排列：

1. `aEdgeIndex`；
2. 公共区间在 A 边上的起始参数；
3. `bEdgeIndex`；
4. `startPoint.x`；
5. `startPoint.y`。

不同边索引之间的相邻 span 不合并。这样可以保留“一条 A 边跨越 B 的多条边”时的索引映射。只有完全相同的 `(aEdgeIndex, bEdgeIndex, startPoint, endPoint)` 结果才做防御性去重，避免底层相交结果重复导致重复业务边。

### 5.5 FindSharedEdges 的行为表

| 场景 | 实施结果 |
|---|---|
| 无接触（两条输入均有效） | `valid=true`，`spans` 为空，`epsUsed == eps` |
| 仅端点接触 | `valid=true`，不产生 span，`epsUsed == eps` |
| 完整共享一条边 | 生成一个覆盖该边的 span |
| 只共享一部分边 | 生成一个正长度 span |
| A 的一条边跨越 B 的多条共线边 | 按 B 的边界切成多个 span，各自保留索引 |
| 共享多条不相邻边 | 各自生成独立 span，不跨边合并 |
| 交叉或在 `eps` 容差下不共线 | `valid=true`，不产生 span，`epsUsed == eps` |
| 含弧线段 | `valid=true`，`spans` 为空，`epsUsed == eps` |
| 非法容差 | `valid=false`，`spans` 为空，`epsUsed == 0.0` |
| 非有限或结构无效输入 | `valid=false`，`spans` 为空，`epsUsed == 0.0` |

---

## 6. HitTestNearestSegment 实施方案

### 6.1 计算步骤

1. 校验 `eps`、查询点和折线。
2. 对每个段使用本模块内部的 `ProjectPointAndDistance` 私有辅助取得夹取到有限段上的投影点、参数和一阶距离。直线段通过 `std::hypot` 计算方向长度、用缩放后的点积计算参数；弧线段先按调用者的 `eps` 执行 `segment.IsValid(eps)`，再在 `PolylineTopology2d.cpp` 内实现与 `Projection.cpp` 语义一致的非导出私有弧线公式：先检查径向角、`segment.Length(eps)`、`rawParameter` 和参数容差均有限；再实现等价的 `SignedAngleDelta`、`ParameterOnArc` 和标量 `Clamp01` 辅助。正 `sweepAngle` 使用 `SignedAngleDelta(startAngle, angle) / sweepAngle`，负 `sweepAngle` 使用 `-SignedAngleDelta(angle, startAngle) / sweepAngle` 得到 `rawParameter`。夹取时，`rawParameter > 1.0` 按查询点到起点、终点的 `Geometry::Distance` 选择较近端点，否则使用本地 `Clamp01(rawParameter)`；两个端点距离必须有限，否则该候选无效；然后调用 `segment.PointAt(parameter, eps)` 得到投影点。`isOnSegment` 必须沿用现有 epsilon 投影语义，使用 `parameterTolerance = eps / segment.Length(eps)` 和 `revolutionParameter = 2*pi / abs(sweepAngle)`，按 `rawParameter <= 1.0 + parameterTolerance || rawParameter >= revolutionParameter - parameterTolerance` 判断。不得直接调用 `Projection.cpp` 的文件内私有函数，也不新增公共投影 API。弧线候选必须同时满足投影点、参数和距离有限；私有辅助不得使用会因 `distanceSquared` 非有限而直接返回无效结果的门禁，但最终 `Geometry::Distance` 非有限时仍丢弃该候选。
3. 投影点和参数必须有限；不以 `SCSegmentProjection2d::distanceSquared` 作为候选有效性的必要条件。
4. 使用现有 `Geometry::Distance(queryPoint, projectedPoint)` 计算一阶距离；距离非有限时跳过该候选。
5. 按距离从小到大更新当前最优结果。
6. 距离相同时保持先出现的候选，从而在按索引升序遍历时自然得到较小边索引。
7. 若设置了 `maxDistance`，只有 `distance <= maxDistance` 才返回 `hit=true`。

### 6.2 确定性规则

- 遍历顺序固定为 `0 .. SegmentCount()-1`。
- 严格使用 `<` 更新最优结果，不用 `<=` 覆盖已有结果。
- 查询点位于相邻边的公共端点时，返回索引较小的相邻边；闭合折线首尾端点按索引 `0` 优先。
- `maxDistance` 要求有限且 `>= 0.0`；非法时返回 `hit=false`。
- `maxDistance` 为零时仅距离为零的结果命中；所有其他情况统一要求 `distance <= maxDistance`。`eps` 只参与投影和几何有效性判断，不扩大最大距离门限。

### 6.3 结果行为

| 场景 | 实施结果 |
|---|---|
| 点在线段内部 | 返回该边及投影点 |
| 点在线段端点 | 返回相邻边中索引较小者 |
| 点在线段外部 | 返回距离最近的边和夹取后的最近点 |
| 空折线或无有效段 | `hit=false` |
| 无效折线或非有限点 | `hit=false` |
| 最近距离超过 `maxDistance` | `hit=false` |
| 多条边距离相同 | 返回索引较小者 |

---

## 7. InsertVertexOnEdge 实施方案

### 7.1 线段校验

1. 校验 `eps`、插入点和折线。
2. 检查 `edgeIndex < polyline.SegmentCount()`；越界时返回无效空折线，避免把需求中的“调用方保证”转化为库内未定义行为。
3. 若折线包含弧线段，返回无效空折线。
4. 读取目标段并转换为 `SCLineSegment2d`。
5. 使用与 `HitTestNearestSegment` 相同的 `ProjectPointAndDistance` 私有辅助获取投影点和参数。
6. 投影点或参数非有限，或使用 `Geometry::Distance(insertPoint, projectedPoint)` 得到的距离非有限或大于 `eps` 时，返回无效空折线。
7. 插入点距离目标边起点或终点不大于 `eps` 时返回原折线，不重复插入；只有距离两个端点都大于 `eps` 时才继续重建。

插入点在容差范围内但坐标未精确落在线上的情况，参考现有 `InsertPoint` 的重建行为：保留调用者给出的 `insertPoint`，不擅自替换为投影点。这表示“容差内允许插入”，不表示新点与目标边几何精确共线；端点距离不大于 `eps` 时按无操作处理。该行为由调用方负责保证输入点来源正确。

### 7.2 顶点重建

只使用 `VertexAt` 读取顶点，再调用现有构造函数重建：

- 开放折线：原顶点序列中，在 `edgeIndex + 1` 位置插入 `insertPoint`；
- 闭合折线：不重复首点，若目标边是最后一条闭合边，则将插入点追加到顶点序列末尾；
- 构造闭合折线时继续由 `SCPolyline2d` 自动连接最后一个顶点和首顶点；
- 原折线保持不变；
- 成功插入后段数增加一，顶点数增加一。

示例：

```text
开放：[P0, P1, P2]，edgeIndex=1
结果：[P0, P1, insertPoint, P2]

闭合：[P0, P1, P2, P3]，edgeIndex=3
结果：[P0, P1, P2, P3, insertPoint]
闭合边由构造函数形成：P3 -> insertPoint -> P0
```

### 7.3 InsertVertexOnEdge 的行为表

| 场景 | 实施结果 |
|---|---|
| 在线段内部插入 | 返回有效折线，段数和顶点数各增加一 |
| 插入点距离目标边端点不大于 `eps` | 返回原折线，不重复插入 |
| 插入点距离目标边大于 `eps` | 返回无效空折线 |
| `edgeIndex` 越界 | 返回无效空折线 |
| 开放折线 | 支持 |
| 闭合折线最后一条边 | 支持，保持不重复首点 |
| 含弧线段 | 返回无效空折线 |
| 非法容差或非有限点 | 返回无效空折线 |

---

## 8. 文件和构建清单

### 8.1 生产代码

新增：

- `Include/Core/PolylineTopology2d.h`
- `Source/Core/PolylineTopology2d.cpp`

修改：

- `Include/Geometry.h`：加入 `Core/PolylineTopology2d.h`；
- `CMakeLists.txt`：将新头文件加入 `SCGEOMETRY_HEADERS`，将新源文件加入 `SCGEOMETRY_SOURCES`。

不修改：

- `SCPolyline2d` 的公开类布局和构造函数；
- 既有 `Intersection`、`Projection`、`Editing` API 签名；
- 第三方源码；
- `build/` 和任何生成目录。

### 8.2 测试代码

新增 `UnitTests/Capabilities/Core/TestPolylineTopology2d.cpp`，并加入 `UnitTests/CMakeLists.txt` 的 `SCGEOMETRY_CAPABILITY_TEST_SOURCES`。

测试只依赖公开 API，不能直接访问 `SCPolyline2d::Impl` 或其他内部实现。单一测试文件内按以下测试套件命名，下面是用例前缀而不是额外测试文件：
- `FindSharedEdgesTest`：使用 `TEST(FindSharedEdgesTest, ...)`；
- `HitTestNearestSegmentTest`：使用 `TEST(HitTestNearestSegmentTest, ...)`；
- `InsertVertexOnEdgeTest`：使用 `TEST(InsertVertexOnEdgeTest, ...)`。


---

## 9. 测试和验收矩阵

### 9.1 FindSharedEdges

至少覆盖：

| 编号 | 场景 | 主要断言 |
|---|---|---|
| FS-1 | 独立矩形 | `valid=true`、空结果、`epsUsed == eps` |
| FS-2 | 完整共享边 | `valid=true`、`epsUsed == eps`、恰好一条 span、长度正确、索引正确 |
| FS-3 | 半边重叠 | `valid=true`、`epsUsed == eps`，只返回重叠区间，长度大于 `eps` |
| FS-4 | L 形轮廓共享边 | `valid=true`、`epsUsed == eps`，不受其他边干扰 |
| FS-5 | 两条不相邻公共边 | `valid=true`、`epsUsed == eps`，返回两条独立 span |
| FS-6 | 多条边轮廓共边 | `valid=true`、`epsUsed == eps`，所有正长度公共区间均可定位 |
| FS-7 | 仅端点接触 | `valid=true`、空 `spans`、`epsUsed == eps` |
| FS-8 | 一边跨越多边 | `valid=true`、`epsUsed == eps`，按边界切分且索引保持 |
| FS-9 | 含弧线段 | `valid=true`、空结果、`epsUsed == eps` |
| FS-10 | `0`、负数、NaN、无穷 eps | `valid=false`、空 `spans`、`epsUsed == 0.0` |
| FS-11 | 两个有效顶点的闭合折线 | `valid=false`、空 `spans`、`epsUsed == 0.0`，拒绝反向重复边语义 |
| FS-12 | 开放折线输入 | `valid=false`、空 `spans`、`epsUsed == 0.0` |
| FS-13 | 反向共享边 | `valid=true`、`epsUsed == eps`，两个方向标志分别正确 |
| FS-14 | 容差临界重叠 | `valid=true`、`epsUsed == eps`，`length <= eps` 被丢弃，稍大于 `eps` 的重叠被保留 |
| FS-15 | 相同输入重复查询 | `valid=true`、`epsUsed == eps`，span 顺序和字段完全稳定 |
| FS-16 | 极大有限坐标导致数值预检失败，以及不同 `eps` 和偏移量的平行边界 | 使用显式 `eps = Geometry::kDefaultEpsilon`，构造两条边长 `L=1e300` 的闭合矩形：`polylineA` 顶点为 `[ (1e308,0), (1e308+L,0), (1e308+L,L), (1e308,L) ]`，`polylineB` 顶点为 `[ (-1e308,0), (-1e308+L,0), (-1e308+L,L), (-1e308,L) ]`；各点、各段长度和每条折线总长度均应有限，但两轮廓间的投影差分在分类器/交集预检中不可表示，整体 `FindSharedEdges` 应返回 `valid=false`、空 `spans`、`epsUsed == 0.0`。正常坐标边界统一使用闭合三角形：`A(d)` 顶点固定为 `[ (0,0), (L,0), (0,L) ]`，`B(d)` 顶点固定为 `[ (0,d), (L,d), (L,L+d) ]`，其中目标边均为 `edgeIndex=0`、长度为 `L=1e6`，其余边不与目标边平行重叠；对每个 `eps` 逐一测试全部三个偏移量 `d={0.5*eps, eps, 2*eps}`，即覆盖 5×3 组组合；预期 `d=0.5*eps` 和 `d=eps` 时 `spans.size()==1`，且唯一 span 的 `aEdgeIndex=0,bEdgeIndex=0` 并具有正长度，`d=2*eps` 时 `spans.empty()`，所有组合均为 `valid=true`、`epsUsed==eps`。角度边界使用固定闭合三角形 `A90` 顶点 `[ (0,0), (L,0), (L/2,L) ]`、`B90` 顶点 `[ (0,0), (0,L), (L,1.2*L) ]`，两条目标边仍为索引 `0`，仅共享一个端点且其余边方向不重合；对同一组 `eps`，预期均为 `valid=true`、空 `spans`、`epsUsed==eps`，以验证夹角恰为 `pi/2` 时 `IsParallel` 和 `ClassifyParallelSegmentProjection` 始终不判为平行；`IntersectAll` 保持现有按线段长度缩放的方向阈值，并在该构造下不产生额外 span |

### 9.2 HitTestNearestSegment

至少覆盖：

| 编号 | 场景 | 主要断言 |
|---|---|---|
| HT-1 | 点击边中部 | 索引、投影点和距离正确 |
| HT-2 | 点击矩形内部 | 返回最近边 |
| HT-3 | 点击顶点 | 返回相邻边中的较小索引 |
| HT-4 | 空折线或无有效线段 | `hit=false` |
| HT-5 | `maxDistance` 超限 | `hit=false` |
| HT-6 | `maxDistance` 恰好命中 | `hit=true`，最大距离边界包含在内 |
| HT-7 | 等距两条边 | 返回较小索引 |
| HT-8 | 弧线段折线 | 使用调用者 `eps` 验证弧线，按同一 `eps` 计算投影参数容差、夹取参数并检查有限结果 |
| HT-9 | 非法点、非法 eps、非法 maxDistance | `hit=false` |
| HT-10 | 极大有限坐标 | 使用线段 `[(0, 0), (1e200, 0)]` 和查询点 `(5e199, 1e189)`；验证 `segmentIndex == 0`，投影参数满足 `abs(parameter - 0.5) <= 1e-12`，投影点满足 `abs(projectedX - 5e199) <= 1e-12 * 1e199`、`abs(projectedY) <= 1e-12 * 1e189`，距离使用相对误差 `abs(distance - 1e189) <= 1e-12 * 1e189`，上述值均有限并返回 `hit=true`，不以平方距离中间值判断失败；测试数据避免在 `1e200` 基准值上叠加远小于其有效精度的增量|

### 9.3 InsertVertexOnEdge

至少覆盖：

| 编号 | 场景 | 主要断言 |
|---|---|---|
| IV-1 | 开放折线边中插点 | 顶点数和段数各增加一 |
| IV-2 | 闭合折线边中插点 | 不重复首点，闭合关系保持 |
| IV-3 | 最后一条闭合边插点 | 新点位置和边顺序正确 |
| IV-4 | 已有顶点插入 | 返回原折线语义，不重复 |
| IV-5 | 点偏离目标边超过 eps | 返回无效折线 |
| IV-6 | `edgeIndex` 越界 | 返回无效折线 |
| IV-7 | 含弧线段 | 返回无效折线 |
| IV-8 | 非法 eps 和非有限点 | 返回无效折线 |
| IV-9 | 原始折线保持不变 | 插入前后原对象的顶点和段数不变 |
| IV-10 | 距离目标边端点恰好等于 eps | 返回原折线，不生成长度等于 `eps` 的短段 |

### 9.4 静态检查项

实现完成后进行源码静态复核：

- 公共头可独立包含，声明和定义命名空间一致；
- 新符号均带 `GEOMETRY_API`；
- 新增实现显式包含所使用的标准头文件，例如 `<algorithm>`、`<cmath>`、`<cstddef>`、`<numbers>` 和 `<vector>`；
- 不通过默认容差覆盖调用者显式传入的 `eps`；
- 公共边长度按 `length <= eps` 丢弃；`length` 非有限时必须清空结果并返回 `valid=false`，且该分支在静态复核中单独确认；距离比较使用一阶距离，不能以平方距离溢出替代有效性判断；
- 不把单点相交误报为公共边；
- 不修改输入折线；
- 不使用未声明的内部类或生成目录文件；
- CMake 清单、统一头入口和测试清单路径一致；
- 文档中的 API、文件名和边界行为与代码保持一致。

按照本仓库 `AGENTS.md` 的离线生成规则，本任务不执行 CMake、编译、程序、测试或其他工具。动态编译和测试由后续工程验收阶段执行。

---

## 10. 实施顺序

### 阶段一：公共接口

1. 需求文档仅作为背景依据，不要求同步或修改；开始代码实现前，必须冻结本实施文档当前版本，并确认开发以本文的 API、边界、失败结果和验收矩阵为唯一实现契约。开发完成后，必须在使用文档中说明 `maxDistance`、`eps`、闭合折线顶点数、弧线段处理、`edgeIndex` 越界和 `epsUsed` 失败语义等调用注意事项。完成契约冻结后，才可创建头文件、修改 CMake、编写代码并进入后续阶段。
2. 加入结果结构和三个函数声明。
3. 检查公共头的最小依赖和 `GEOMETRY_API` 标记。
4. 接入 `Geometry.h`、根 CMake 公开头清单。

### 阶段二：公共边查询

1. 编写容差、折线和线段转换辅助函数。
2. 复用 `IntersectAll` 获取重叠端点。
3. 实现正长度过滤、方向标志和稳定排序。
4. 对弧线、端点接触、退化区间和非法输入执行契约分支。

### 阶段三：最近边查询

1. 实现 `ProjectPointAndDistance` 私有辅助和无最大距离的基础扫描。
2. 增加最大距离重载和参数校验。
3. 固定等距情况下的索引裁决。

### 阶段四：按边插点

1. 实现目标边索引和直线段门禁。
2. 使用投影校验插入点。
3. 按开放、闭合两种顶点序列重建折线。
4. 复核最后闭合边、端点去重和原对象不变性。

### 阶段五：测试源码和静态复核

1. 创建 Core 能力测试文件。
2. 将测试文件加入 UnitTests CMake 清单。
3. 按 FS、HT、IV 矩阵补齐正常、边界、失败和确定性断言。
4. 对照本文件逐项复核接口与行为，并在开发完成后补充使用文档中的调用注意事项。

---

## 11. Quantity 消费边界

Quantity 侧只消费几何结果，不在业务层复制公共边查找算法：

```text
获取筏板轮廓
  -> Geometry::FindSharedEdges
  -> 检查 valid 和 spans
  -> 业务层根据标高差推导变截面类型
  -> 写入 EdgeInfo 和交互状态
```

推荐的消费位置仍为需求文档中的：

- `Source/Modeling/SCSlopeEdgeGeometry.h/.cpp`
- `Source/Interaction/SCSlopeEdgeHitTest.cpp`
- `Source/Interaction/SCSlopeEdgeInteractiveDriver.cpp`

SCGeometry 不读取 Quantity 的 `DrawObject`、JSON、标高或构件类型字段，也不负责提示文本和命令回滚。

---

## 12. 本轮明确不实现的内容

1. 多多边形布尔运算。
2. 弧线与弧线、弧线与直线的公共边查找。
3. 3D 实体公共边或 BRep 共边语义。
4. 空间索引、并行扫描、异步 API 和跨调用缓存。
5. Quantity 的筏板业务参数推导和数据持久化。
6. 不对 `SCPolyline2d` 增加可变顶点容器或公开重建辅助 API；一期重建继续使用现有构造函数。

弧线公共边、一般曲线重叠和更高效的批量查询应作为独立需求评估，不能由本轮直线能力的测试结果推导支持。

---

## 13. 交付判定

满足以下条件后，本需求的 SCGeometry 实施部分才可标记完成：

- 公共头、源码、统一头入口和 CMake 清单齐全；
- 三个 API 的失败规则、容差规则和确定性规则与本文一致；
- FS、HT、IV 测试矩阵均有对应测试源码；
- `FindSharedEdges` 不把点接触和交叉误报为公共边；
- 多边跨越场景保留正确的两侧边索引；
- `HitTestNearestSegment` 的等距裁决稳定；
- `InsertVertexOnEdge` 不修改原始折线，且开放、闭合折线均保持连续性；
- 公共 API 的头文件独立包含和安装后消费者检查由工程验收完成；
- `docs/使用/使用说明.md` 已补充 `maxDistance`、`eps`、闭合折线顶点数、弧线段处理、`edgeIndex` 越界和 `epsUsed` 失败语义等调用注意事项。
- 动态编译与测试通过后，另行更新本文状态和验收记录。




