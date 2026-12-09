# SCGeometry G-10 与 G-11 实施方案

> 本文保留 G-10、G-11 的实施阶段设计。两项 Geometry 能力已实现，Quantity 接入仍待完成。当前待交付能力见 [G-12 曲线与多边形区域裁剪实施方案](SCGeometry-G12曲线区域裁剪实施方案.md)。

## 1. 适用范围

本文承接 `D:\code\stablecore\Quantity\Docs\Design\Geometry\SCGeometry能力差距需求.md`，记录下列能力的原实施方案：

- G-10：三维单位轴-角旋转；
- G-11：有限正交查询体与三角网格关系。

G-01～G-09 已在当前 Geometry 中形成公开接口、实现、能力测试和状态证据契约，已从上游需求正文删除。当前判断依据包括 `BulgeToArc`、`BoundsWithStatus`、`SampleCurve`、`ClipCurveToDepthRangeWithStatus`、`ValidateCadGeometry`、`NormalizeParameter`、`TransformCurveParameterRangeWithStatus` 和 `IntersectCurvesWithStatus`，以及对应能力声明和 `UnitTests/Capabilities` 测试。

本方案只描述实现边界和验收方式，不在 Quantity 内复制几何算法。实现阶段遵守 Geometry 仓库的离线规则：只修改源码、CMake 和文档，不编译、不运行测试、不修改生成目录。

## 2. 共同设计约束

1. 新接口使用结构化状态结果，至少包含 `state/status`、`payloadValid`、`payload` 和 `evidence`；`payloadValid=false` 时调用方不得读取 payload。成功结果必须显式将 `evidence.reasons` 设为 `None`，不能依赖默认值。
2. 所有点、向量、角度、矩阵、容差和中间结果先检查有限性。非法输入返回 `InvalidInput`；G-10 无法证明结果完整或数值安全时返回 `Unknown`，G-11 对应返回 `Incomplete` 或 `BudgetExhausted`，不能用普通失败值伪装成几何结论。`Unrepresentable` 只表示数值不可表示，证明不足使用 `NoProof` 或相应原因。
3. 所有距离容差使用 `SCGeometryTolerance3d`；单位轴校验使用独立的无量纲单位长度容差，不能把长度容差直接当作单位轴误差。
4. 结果契约必须区分操作状态 `NoResult` 与关系分类 `Outside`、`BoundaryTouch`、`Intersects`、`Inside` 的几何含义，并通过证据字段说明判定是否完整。
5. 保持现有 `SCTransform3d`、`TriangleMesh`、`SCBox3d` 和 `PolyhedronBody` 的接口兼容；新增能力以新头文件和新符号提供。

## 3. G-10 三维单位轴-角旋转

### 3.1 目标接口

新增 `Include/Core/Transform3d.h`，直接包含 `Support/Epsilon.h`、`Export/GeometryExport.h`、`Types/SCGeometryEvidence.h`、`Types/Geometry3d/SCGeometryTypes3d.h` 和 `Types/Geometry3d/SCVector3.h`，不依赖 `Geometry.h`，并提供：

```cpp
struct GEOMETRY_API SCVectorRotationTolerance3d
{
    SCGeometryTolerance3d geometry{};
    double unitAxisEpsilon{Geometry::kDefaultEpsilon};

    // geometry 必须有效，unitAxisEpsilon 必须有限且满足 0 <= unitAxisEpsilon < 1。
    [[nodiscard]] bool IsValid() const;
};

struct GEOMETRY_API SCVectorRotationResult3d
{
    SCGeometryOperationState state{SCGeometryOperationState::InvalidInput};
    bool payloadValid{false};
    SCVector3d payload{};
    SCGeometryEvidenceStatus evidence{};
};

[[nodiscard]] GEOMETRY_API SCVectorRotationResult3d RotateVectorAroundAxisWithStatus(
    const SCVector3d& vector,
    const SCVector3d& unitAxis,
    double angleRadians,
    const SCVectorRotationTolerance3d& tolerance = {});
```

接口采用当前 `SCTransform3d` 的列向量语义。正角度遵守右手规则；旋转只作用于向量，不附带平移。后续如确有相机变换构造需求，再增加 `SCTransform3d::RotationAroundAxis` 工厂，并复用同一内部数值核，不能形成第二套 Rodrigues 实现。

### 3.2 输入与状态契约

- `vector`、`unitAxis`、`angleRadians` 和容差必须有限；`tolerance.IsValid()` 失败或存在非有限输入时返回 `InvalidInput`，`payloadValid=false`。
- `unitAxis` 必须具有有限、非零长度，并满足 `abs(length - 1) <= tolerance.unitAxisEpsilon`；不满足时返回 `InvalidInput`，证据原因使用 `InvalidNormal` 或等价的旋转专用原因。
- 旋转向量允许为零向量；零向量的成功结果仍为零向量。
- 零角度直接返回输入向量，但仍须先完成全部输入校验。
- 有限合法输入在中间乘加、三角函数或结果回代无法保持有限时返回 `Unknown + Unrepresentable`；角度约化、误差传播或长度保持无法证明时返回 `Unknown + NoProof`，不得返回部分结果。
- 成功结果必须保持长度，且结果分量有限；`evidence.region` 和 `evidence.negativeCompleteness` 设为 `Verified`，不适用的 `hit` 与 `optimality` 保持 `NotApplicable`，并显式将 `evidence.reasons` 设为 `None`。未知结果将不能证明的对应证据字段设为 `Unknown`。

### 3.3 数值实现

使用 Rodrigues 公式：

```text
v' = v*cos(theta) + (k×v)*sin(theta) + k*(k·v)*(1-cos(theta))
```

实现要求：

1. 对角度先使用 `sin`、`cos` 的稳定求值；不手工用固定周期取模替代标准库对大有限角度的处理。
2. 对接近零角度使用 `sin(theta)` 与 `1-cos(theta)` 的稳定形式，避免 `1-cos(theta)` 的消去误差；可使用 `std::fma` 或等价的局部补偿。
3. 计算叉积、点积和线性组合后逐分量检查有限性，并检查长度保持误差是否落入由输入长度、角度和单位轴容差推导的界内。
4. 不把轴重新归一化后默默改变调用者语义。通过单位轴校验后可以使用内部副本，但输出证据必须对应传入轴的校验结果。
5. `angleRadians` 可以为任意有限正负值；接近半周和大正负角不得改变方向约定。

### 3.4 文件与测试

计划修改或新增：

- 新增 `Include/Core/Transform3d.h`；
- 新增 `Source/Core/Transform3d.cpp`；
- 修改 `Include/Geometry.h`，引入新公开头；
- 修改 `CMakeLists.txt`，登记头文件和实现；
- 新增 `UnitTests/Capabilities/Geometry3d/TestTransform3d.cpp`；
- 修改公开头独立编译清单，将 `Transform3d.h`、`SCConvexPolyhedron3d.h`、`QueryVolume3d.h` 和 `GeometryCapabilities.h` 分别独立包含；包消费者清单验证新符号导出。

能力测试覆盖：三个基轴、任意斜轴、正负角度、零角度、接近零角度、接近半周、大角度、零向量、长度保持、非单位轴、零轴、非有限向量/轴/角度、非法容差（包括 `unitAxisEpsilon >= 1`）和不可表示结果。每个失败场景都检查状态和 `payloadValid`，不能只检查返回向量。

### 3.5 Quantity 接入边界

Quantity 删除 `SC3DViewportController::RotateAboutAxis` 中的 Rodrigues 公式，改为调用 `RotateVectorAroundAxisWithStatus`。调用方必须检查状态、payload 有效性和证据；失败时保留相机操作失败或缺口状态，不回退到 Quantity 自有旋转算法。

## 4. G-11 有限正交查询体与三角网格关系

### 4.1 有限凸体类型

新增 `Include/Brep/SCConvexPolyhedron3d.h`，直接包含 `<array>`、`<cstddef>`、`Export/GeometryExport.h`、`Types/Geometry3d/SCGeometryTypes3d.h` 和 `Types/Geometry3d/SCPlane.h`，不依赖 `Geometry.h`；按现有 `PolyhedronBody` 的类级导出约定定义 `class GEOMETRY_API SCConvexPolyhedron3d`。类型至少保存：

- 按固定顺序排列的有限顶点；
- 六个有向边界平面或等价的凸半空间；平面法向统一保存为有限单位法向，或同时保存法向长度并在距离比较时完成换算；
- 面、棱、顶点的确定性索引关系；
- 体积和有效性检查所需的缓存或可重建数据。

按现有 `PolyhedronBody` 的值类型约定，默认构造对象无效，复制和移动保持值语义，并提供 `IsValid(const SCGeometryTolerance3d&)`、顶点和边界平面只读访问以及计数接口。正式对象只能由经过验证的工厂或状态入口建立；不提供可绕过验证的公开原始面集构造函数，无效对象不能被 Quantity 当作查询体使用。

### 4.2 状态结果和公开入口

新增 `Include/Core/QueryVolume3d.h`，直接包含 `<array>`、`<cstdint>`、`Export/GeometryExport.h`、`Types/SCGeometryEvidence.h`、`Types/Geometry3d/SCGeometryTypes3d.h`、`Brep/SCConvexPolyhedron3d.h` 和 `Geometry3d/TriangleMesh.h`，不依赖 `Geometry.h`，并提供：

```cpp
enum class SCGeometryRelation3d : std::uint8_t
{
    Outside,
    BoundaryTouch,
    Intersects,
    Inside
};

enum class SCGeometryRelationStatus : std::uint8_t
{
    Complete,
    InvalidInput,
    Incomplete,
    BudgetExhausted
};

struct GEOMETRY_API SCFiniteOrthographicQueryVolumeResult3d
{
    SCGeometryRelationStatus status{SCGeometryRelationStatus::InvalidInput};
    bool payloadValid{false};
    SCConvexPolyhedron3d payload{};
    SCGeometryEvidenceStatus evidence{};
};

[[nodiscard]] GEOMETRY_API SCFiniteOrthographicQueryVolumeResult3d
BuildFiniteOrthographicQueryVolumeWithStatus(
    const std::array<SCPoint3d, 8>& orderedCorners,
    const SCGeometryTolerance3d& tolerance);

struct GEOMETRY_API SCGeometryRelationPayload3d
{
    SCGeometryRelation3d relation{SCGeometryRelation3d::Outside};
    bool allTrianglesInsideOrBoundaryTouch{false};
};

struct GEOMETRY_API SCGeometryRelationResult3d
{
    SCGeometryRelationStatus status{SCGeometryRelationStatus::InvalidInput};
    bool payloadValid{false};
    SCGeometryRelationPayload3d payload{};
    SCGeometryEvidenceStatus evidence{};
};

[[nodiscard]] GEOMETRY_API SCGeometryRelationResult3d
RelateTriangleMeshToConvexVolumeWithStatus(
    const TriangleMesh& triangleMesh,
    const SCConvexPolyhedron3d& finiteConvexVolume,
    const SCGeometryTolerance3d& tolerance);
```

`SCConvexPolyhedron3d` 的按值成员需要在结果结构声明前完成完整定义；避免在公共状态头中引入循环依赖。对查询体构造结果，`Complete` 表示八角点已完成验证并且 `payloadValid=true`；对网格关系结果，`Complete` 表示所有三角形关系均已完成并且 `payloadValid=true`。`Incomplete` 表示有限计算无法证明几何结论，`BudgetExhausted` 仅表示实现使用的工作预算已耗尽；初版固定候选轴 SAT 不使用搜索预算，因此正常路径不产生 `BudgetExhausted`，但必须保留该状态的传播契约。前者使用 `NoProof` 或 `Unrepresentable`，后者使用 `SearchIncomplete` 或 `SampleBudgetExceeded`。`Complete` 结果将 `evidence.region` 和 `evidence.negativeCompleteness` 设为 `Verified` 并将原因设为 `None`；`Incomplete` 或 `BudgetExhausted` 将完整性证据设为 `Unknown`；`InvalidInput` 原因设为 `InvalidInput`。`InvalidInput`、`Incomplete` 和 `BudgetExhausted` 均为不可消费结果。`payload.allTrianglesInsideOrBoundaryTouch` 必须明确表示每个正式三角形的关系都属于 `Inside` 或 `BoundaryTouch`，空网格不满足该条件。若需要逐三角形诊断索引，另增不改变上述主结果布局的诊断接口。

### 4.3 查询体构造规则

`orderedCorners` 固定为：

```text
0 近平面左上，1 近平面右上，2 近平面右下，3 近平面左下，
4 远平面左上，5 远平面右上，6 远平面右下，7 远平面左下。
```

构造入口按以下顺序处理：

1. 先检查 `tolerance.IsValid()`，再检查八个点有限，拒绝空体、重复点和不可表示的坐标。G-11 还要求 `0 <= tolerance.angleEpsilon < 1`，否则返回 `InvalidInput`；该上限用于保证方向比较和候选轴去重保持可证明的余弦阈值。
2. 检查近、远平面各自是非退化正交矩形：相邻边互相垂直，对边平行且长度一致；正交、平行和方向夹角比较统一使用 `angleEpsilon`，边长和端点距离比较使用 `distanceEpsilon`。近远对应边方向用 `angleEpsilon`、长度用 `distanceEpsilon` 验证一致。四条近远对应的深度边必须有限、长度和相互差异按 `distanceEpsilon` 验证，且不能退化。
3. 检查深度边按 `angleEpsilon` 垂直于近、远平面，远平面必须是近平面沿同一深度方向的正向平移，四个对应位移的方向按 `angleEpsilon`、长度和分量按 `distanceEpsilon` 验证一致；跨度必须大于 `distanceEpsilon`，近平面与远平面不能交换或重合。计算六个边界平面并统一为“体内满足半空间”的方向。
4. 检查六个面构成闭合凸体：每个顶点满足全部半空间，所有面法向非零，面面积严格大于 `distanceEpsilon * distanceEpsilon`、体积严格大于 `distanceEpsilon * distanceEpsilon * distanceEpsilon`，且不存在自交或凹陷；这些乘积或相关比较发生溢出、下溢或无法证明时返回 `Incomplete`。
5. 构造 `SCConvexPolyhedron3d`，保留输入角点顺序和稳定面索引；任一步骤无法证明时返回 `Incomplete` 或 `BudgetExhausted`，并保持 `payloadValid=false`，不能返回近似查询体。

实现不得通过 `SCBox3d`、AABB 或八个顶点采样替代凸体验证。对相机生成的正常正交角点，构造结果应为确定性 `Complete + payloadValid=true`。

### 4.4 三角形与凸体关系

对每个正式三角形执行基于有限浮点数和统一容差的正式关系判断；空网格、无效索引或退化三角形返回 `InvalidInput`，不产生关系 payload：

- 先验证容差、网格、三角形索引、顶点和查询体有效；退化三角形按输入无效处理，不能把退化面当作普通相交面。
- 使用凸体六个面法向、三角形法向以及三角形边与凸体棱的叉积作为 SAT 候选分离轴；每条保留轴先用稳定范数归一化，零轴直接跳过，无法证明非零或归一化结果有限时返回 `Incomplete`。归一化后投影间隙才使用线性 `distanceEpsilon` 比较。
- 对每条轴以带符号投影区间比较判定分离、边界接触和体内相交；严格分离间隙超过 `distanceEpsilon` 时为 `Outside`，零面积接触、与边界共面的正面积重叠或容差带内接触均为 `BoundaryTouch`，只有穿入体内并具有超过 `distanceEpsilon` 的正深度时才为 `Intersects`。比较过程使用同一 `distanceEpsilon`，避免因单点误差把接触归为外部。
- 三角形全部顶点严格位于体内且到所有边界的最小距离均大于 `distanceEpsilon` 时分类为 `Inside`；距离落入容差带或仅触碰面、棱、顶点时分类为 `BoundaryTouch`；存在穿越或部分重叠时分类为 `Intersects`；存在可证明分离轴时分类为 `Outside`。
- 不使用网格 AABB、单条射线、顶点命中或固定采样作为最终关系结果。

网格聚合规则固定为：

- 任一三角形无法完成稳定判定时返回 `Incomplete` 或 `BudgetExhausted`，`payloadValid=false`；
- 有 `Intersects`，或同时存在 `Inside` 与 `Outside` 时返回 `Intersects`；
- 没有上述情况但至少有一个 `BoundaryTouch` 时返回 `BoundaryTouch`；
- 没有 `BoundaryTouch` 且至少有一个 `Inside` 时返回 `Inside`；
- 只有 `Outside` 时返回 `Outside`；
- `payload.allTrianglesInsideOrBoundaryTouch` 当且仅当网格非空且每个三角形均为 `Inside` 或 `BoundaryTouch` 时为 `true`。

`Window` 消费者只接受 `Complete` 且 `payload.allTrianglesInsideOrBoundaryTouch=true` 的结果；`Crossing` 接受 `BoundaryTouch`、`Intersects` 或 `Inside`，拒绝 `Outside`。任何失败状态都不能生成正式候选。

### 4.5 文件与测试

计划修改或新增：

- 新增 `Include/Brep/SCConvexPolyhedron3d.h`；
- 新增 `Source/Brep/SCConvexPolyhedron3d.cpp`；
- 新增 `Include/Core/QueryVolume3d.h`；
- 新增 `Source/Core/QueryVolume3d.cpp`；
- 修改 `Include/Geometry.h`、`CMakeLists.txt` 和公开头独立编译清单，由伞头引入并将 `SCConvexPolyhedron3d.h`、`QueryVolume3d.h` 和 `GeometryCapabilities.h` 纳入安装与独立包含检查；
- 新增 `UnitTests/Capabilities/Geometry3d/TestQueryVolume3d.cpp`；
- 新增 `Include/Core/GeometryCapabilities.h`、`Source/Core/GeometryCapabilities.cpp`，提供 G-10/G-11 的通用能力声明；
- 更新 `docs/使用/使用说明.md` 和 `docs/质量/几何能力矩阵.md`，记录入口、状态和当前支持边界；
- 新增包消费者对构造、关系查询、能力声明和失败状态的实际成员调用。

测试覆盖：八角点顺序和有限性、近远平面反向、近平面或远平面非矩形、深度边不平行或不垂直、平面不共面、边界不闭合、凹陷或非凸点集、零体积、非有限输入、容差边界；空网格、三角形完全包含、面接触、棱接触、顶点接触、穿越相交、完全在外、退化三角形、退化查询体、仅边界与外部混合、内部与外部混合、多个三角形聚合和状态传播。测试必须验证没有 AABB 误报，并核对 `status`、`payloadValid` 和 `payload.allTrianglesInsideOrBoundaryTouch` 的组合。

### 4.6 Quantity 接入边界

Quantity 只用冻结的相机数学生成八个角点，调用 `BuildFiniteOrthographicQueryVolumeWithStatus`；不得在本地构造 `SCConvexPolyhedron3d`、检查凸性或推导面方程。对三角网格快照只调用 `RelateTriangleMeshToConvexVolumeWithStatus`，`Window` 额外检查 `payload.allTrianglesInsideOrBoundaryTouch`，`Crossing` 按 `payload.relation` 决定候选，失败状态保留阻塞原因。

## 5. 能力声明与里程碑

新增通用几何能力声明，不把动态观察能力塞入 `SCCadGeometryCapabilities`：

```cpp
struct GEOMETRY_API SCGeometryCapabilities
{
    std::uint32_t algorithmVersion{1};
    bool axisAngleRotation{false};
    bool finiteOrthographicQueryVolume{false};
    bool triangleMeshConvexVolumeRelation{false};
};

[[nodiscard]] GEOMETRY_API SCGeometryCapabilities GetGeometryCapabilities();
```

`SCGeometryCapabilities` 和 `GetGeometryCapabilities()` 放在 `Include/Core/GeometryCapabilities.h` 与 `Source/Core/GeometryCapabilities.cpp`；公共头直接包含所需的 `<cstdint>` 和 `Export/GeometryExport.h`，并由 `Include/Geometry.h` 统一引入。能力字段只有在对应实现、能力测试和包消费者验证全部具备后才逐项开启；`algorithmVersion` 在同一发布版本内保持稳定，M5a 开启 G-10 时使用 1，M5b 开启 G-11 相关字段时递增到 2，M5c 的跨能力验收和文档迁移不单独递增，后续只有支持集合扩展才递增并同步记录。发布顺序：

1. M5a：G-10 旋转入口、状态契约、测试和 Quantity 调用迁移；
2. M5b：`SCConvexPolyhedron3d`、有限正交查询体构造、三角网格关系、测试和 Quantity 三维框选接入；
3. M5c：跨能力验收、公开文档更新和缺口标记迁移。

## 6. 总体验收门槛

- 新增公开头可独立包含，公共伞头和 Windows 包消费者能够实际调用新增非内联符号及能力声明；
- 所有状态结果在失败时保持 `payloadValid=false`，不以空 payload 表示未知结果；
- G-10 通过右手方向、长度保持、边界输入和大角度稳定性验收；
- G-11 通过八角点构造、闭合凸性、非退化性、四类关系和非法输入验收；
- Quantity 删除本地轴角旋转、查询体构造、凸性判断和三角形关系算法；
- 只有能力声明开启且状态为 `Complete`/`HasResult`、证据满足消费门槛时，Quantity 才移除对应缺口标记；
- 仍无法证明的结果必须继续返回结构化未知状态：G-10 使用 `Unknown`，G-11 使用 `Incomplete` 或 `BudgetExhausted`；不能用 AABB、射线、顶点采样或固定近似替代正式能力。
