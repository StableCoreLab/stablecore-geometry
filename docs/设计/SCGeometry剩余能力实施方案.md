# SCGeometry 剩余能力实施方案

## 1. 适用范围

本文承接 `D:\code\stablecore\Quantity\Docs\Design\Geometry\SCGeometry能力差距需求.md`，只保留当前 Geometry 尚未实现的能力：

- G-10：三维单位轴-角旋转；
- G-11：有限正交查询体与三角网格关系。

G-01～G-09 已在当前 Geometry 中形成公开接口、实现、能力测试和状态证据契约，已从上游需求正文删除。当前判断依据包括 `BulgeToArc`、`BoundsWithStatus`、`SampleCurve`、`ClipCurveToDepthRangeWithStatus`、`ValidateCadGeometry`、`NormalizeParameter`、`TransformCurveParameterRangeWithStatus` 和 `IntersectCurvesWithStatus`，以及对应能力声明和 `UnitTests/Capabilities` 测试。

本方案只描述实现边界和验收方式，不在 Quantity 内复制几何算法。实现阶段遵守 Geometry 仓库的离线规则：只修改源码、CMake 和文档，不编译、不运行测试、不修改生成目录。

## 2. 共同设计约束

1. 新接口使用结构化状态结果，至少包含 `state/status`、`payloadValid`、`payload` 和 `evidence`；`payloadValid=false` 时调用方不得读取 payload。
2. 所有点、向量、角度、矩阵、容差和中间结果先检查有限性。非法输入返回 `InvalidInput`，无法证明结果完整或数值安全时返回 `Unknown`，不能用普通失败值伪装成几何结论。
3. 所有距离容差使用 `SCGeometryTolerance3d`；单位轴校验使用独立的无量纲单位长度容差，不能把长度容差直接当作单位轴误差。
4. 结果分类必须区分 `NoResult`、`BoundaryTouch`、`Intersects` 和 `Inside` 的几何含义，并通过证据字段说明判定是否完整。
5. 保持现有 `SCTransform3d`、`TriangleMesh`、`SCBox3d` 和 `PolyhedronBody` 的接口兼容；新增能力以新头文件和新符号提供。

## 3. G-10 三维单位轴-角旋转

### 3.1 目标接口

新增 `Include/Core/Transform3d.h`，提供：

```cpp
struct SCVectorRotationTolerance3d
{
    SCGeometryTolerance3d geometry{};
    double unitAxisEpsilon{Geometry::kDefaultEpsilon};

    [[nodiscard]] bool IsValid() const;
};

struct SCVectorRotationResult3d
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

- `vector`、`unitAxis`、`angleRadians` 和容差必须有限；非有限输入返回 `InvalidInput`，`payloadValid=false`。
- `unitAxis` 必须具有有限、非零长度，并满足 `abs(length - 1) <= tolerance.unitLengthEpsilon`；不满足时返回 `InvalidInput`，证据原因使用 `InvalidNormal` 或等价的旋转专用原因。
- 旋转向量允许为零向量；零向量的成功结果仍为零向量。
- 零角度直接返回输入向量，但仍须先完成全部输入校验。
- 有限合法输入在中间乘加、三角函数或结果回代无法保持有限时返回 `Unknown + Unrepresentable`，不得返回部分结果。
- 成功结果必须保持长度，且结果分量有限；证据标记为已验证。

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
- 修改公开头独立编译与包消费者清单，验证新符号导出。

能力测试覆盖：三个基轴、任意斜轴、正负角度、零角度、接近零角度、接近半周、大角度、零向量、长度保持、非单位轴、零轴、非有限向量/轴/角度、非法容差和不可表示结果。每个失败场景都检查状态和 `payloadValid`，不能只检查返回向量。

### 3.5 Quantity 接入边界

Quantity 删除 `SC3DViewportController::RotateAboutAxis` 中的 Rodrigues 公式，改为调用 `RotateVectorAroundAxisWithStatus`。调用方必须检查状态、payload 有效性和证据；失败时保留相机操作失败或缺口状态，不回退到 Quantity 自有旋转算法。

## 4. G-11 有限正交查询体与三角网格关系

### 4.1 有限凸体类型

新增 `Include/Brep/SCConvexPolyhedron3d.h`，定义有限闭合凸体值类型 `SCConvexPolyhedron3d`。类型至少保存：

- 按固定顺序排列的有限顶点；
- 六个有向边界平面或等价的凸半空间；
- 面、棱、顶点的确定性索引关系；
- 体积和有效性检查所需的缓存或可重建数据。

构造函数不接受未经校验的任意面集合作为正式结果。公开工厂或状态入口负责建立对象并返回结构化失败；无效对象不能被 Quantity 当作查询体使用。

### 4.2 状态结果和公开入口

新增 `Include/Core/QueryVolume3d.h`，提供：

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

struct SCFiniteOrthographicQueryVolumeResult3d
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

struct SCGeometryRelationResult3d
{
    SCGeometryRelation3d relation{SCGeometryRelation3d::Outside};
    SCGeometryRelationStatus status{SCGeometryRelationStatus::InvalidInput};
    bool payloadValid{false};
    SCGeometryEvidenceStatus evidence{};
};

[[nodiscard]] GEOMETRY_API SCGeometryRelationResult3d
RelateTriangleMeshToConvexVolumeWithStatus(
    const TriangleMesh& triangleMesh,
    const SCConvexPolyhedron3d& finiteConvexVolume,
    const SCGeometryTolerance3d& tolerance);
```

`SCConvexPolyhedron3d` 的按值成员需要在结果结构声明前完成完整定义；避免在公共状态头中引入循环依赖。关系结果如需提供诊断索引，另增不改变上述主结果布局的逐三角形诊断结果接口。

### 4.3 查询体构造规则

`orderedCorners` 固定为：

```text
0 近平面左上，1 近平面右上，2 近平面右下，3 近平面左下，
4 远平面左上，5 远平面右上，6 远平面右下，7 远平面左下。
```

构造入口按以下顺序处理：

1. 检查八个点和容差有限，拒绝空体、重复点和不可表示的坐标。
2. 检查近、远平面各自共面，四边形边界方向一致，近远对应边方向一致；计算六个边界平面并统一为“体内满足半空间”的方向。
3. 检查近远平面顺序和深度跨度。跨度必须大于 `distanceEpsilon`，近平面与远平面不能交换或重合。
4. 检查六个面构成闭合凸体：每个顶点满足全部半空间，所有面法向非零，面面积和体积均超过容差，且不存在自交或凹陷。
5. 构造 `SCConvexPolyhedron3d`，保留输入角点顺序和稳定面索引；任一步骤无法证明时返回 `Incomplete` 或 `payloadValid=false`，不能返回近似查询体。

实现不得通过 `SCBox3d`、AABB 或八个顶点采样替代凸体验证。对相机生成的正常正交角点，构造结果应为确定性 `Complete + payloadValid=true`。

### 4.4 三角形与凸体关系

对每个正式三角形执行三角形与凸多面体的有限精确关系判断：

- 先验证网格、三角形索引、顶点和查询体有效；退化三角形按输入无效处理，不能把退化面当作普通相交面。
- 使用凸体六个面法向、三角形法向以及三角形边与凸体棱的叉积作为 SAT 候选分离轴。
- 对每条轴以带符号投影区间比较判定分离、边界接触和正体积/正面积相交；比较过程使用 `distanceEpsilon` 的一致扩张，避免因单点误差把接触归为外部。
- 三角形全部顶点严格位于体内且与所有边界有正距离时分类为 `Inside`；仅触碰面、棱或顶点时分类为 `BoundaryTouch`；存在穿越或部分重叠时分类为 `Intersects`；存在可证明分离轴时分类为 `Outside`。
- 不使用网格 AABB、单条射线、顶点命中或固定采样作为最终关系结果。

网格聚合规则固定为：

- 所有三角形均为 `Outside` 时返回 `Outside`；
- 所有三角形均为 `Inside`，且没有边界接触时返回 `Inside`；
- 仅有 `Inside` 与 `BoundaryTouch` 时返回 `BoundaryTouch`；
- 出现 `Intersects`，或同时存在体内与体外三角形时返回 `Intersects`；
- 任一三角形无法完成稳定判定时返回 `Incomplete` 或 `BudgetExhausted`，`payloadValid=false`。

`Window` 消费者只接受 `Complete` 且所有三角形为 `Inside` 或 `BoundaryTouch` 的结果；`Crossing` 接受 `BoundaryTouch`、`Intersects` 或 `Inside`，拒绝 `Outside`。任何失败状态都不能生成正式候选。

### 4.5 文件与测试

计划修改或新增：

- 新增 `Include/Brep/SCConvexPolyhedron3d.h`；
- 新增 `Source/Brep/SCConvexPolyhedron3d.cpp`；
- 新增 `Include/Core/QueryVolume3d.h`；
- 新增 `Source/Core/QueryVolume3d.cpp`；
- 修改 `Include/Geometry.h`、`CMakeLists.txt` 和公开头独立编译清单；
- 新增 `UnitTests/Capabilities/Geometry3d/TestQueryVolume3d.cpp`；
- 新增包消费者对构造、关系查询和失败状态的实际成员调用。

测试覆盖：八角点顺序和有限性、近远平面反向、平面不共面、边界不闭合、凹陷或非凸点集、零体积、非有限输入、容差边界；三角形完全包含、面接触、棱接触、顶点接触、穿越相交、完全在外、退化三角形、退化查询体、多个三角形聚合和状态传播。测试必须验证没有 AABB 误报，并核对 `status` 与 `payloadValid` 的组合。

### 4.6 Quantity 接入边界

Quantity 只用冻结的相机数学生成八个角点，调用 `BuildFiniteOrthographicQueryVolumeWithStatus`；不得在本地构造 `SCConvexPolyhedron3d`、检查凸性或推导面方程。对三角网格快照只调用 `RelateTriangleMeshToConvexVolumeWithStatus`，按 `Complete` 和关系枚举决定窗口/交叉候选，失败状态保留阻塞原因。

## 5. 能力声明与里程碑

新增通用几何能力声明，不把动态观察能力塞入 `SCCadGeometryCapabilities`：

```cpp
struct SCGeometryCapabilities
{
    std::uint32_t algorithmVersion{1};
    bool axisAngleRotation{false};
    bool finiteOrthographicQueryVolume{false};
    bool triangleMeshConvexVolumeRelation{false};
};
```

建议提供 `GetGeometryCapabilities()`，并在两个能力完成、对应能力测试和包消费者验证全部具备后再逐项开启。发布顺序：

1. M5a：G-10 旋转入口、状态契约、测试和 Quantity 调用迁移；
2. M5b：`SCConvexPolyhedron3d`、有限正交查询体构造、三角网格关系、测试和 Quantity 三维框选接入；
3. M5c：跨能力验收、公开文档更新和缺口标记迁移。

## 6. 总体验收门槛

- 新增公开头可独立包含，公共伞头和 Windows 包消费者能够实际调用新增非内联符号；
- 所有状态结果在失败时保持 `payloadValid=false`，不以空 payload 表示未知结果；
- G-10 通过右手方向、长度保持、边界输入和大角度稳定性验收；
- G-11 通过八角点构造、闭合凸性、非退化性、四类关系和非法输入验收；
- Quantity 删除本地轴角旋转、查询体构造、凸性判断和三角形关系算法；
- 只有能力声明开启且状态为 `Complete`/`HasResult`、证据满足消费门槛时，Quantity 才移除对应缺口标记；
- 仍无法证明的结果必须继续返回结构化未知状态，不能用 AABB、射线、顶点采样或固定近似替代正式能力。