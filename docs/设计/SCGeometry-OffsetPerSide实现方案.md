# SCGeometry 多边形按边独立偏移实现方案

> 状态：已实现，已完成代码审查与相关测试
> 适用仓库：`SCGeometry / Geometry`
> 需求来源：Quantity 仓库 `Docs/SCGeometry-OffsetPerSide需求.md`
> 方案范围：实现并验证 `SCPolygon2d` 的按边偏移 API。

## 1. 方案结论

在现有 `Offset` API 族中新增 `SCPolygon2d` 的按边偏移重载，冻结的导出参数类型使用 `std::span<const double>`。需求中所说的 `std::vector<double>` 是调用方的输入容器要求，不作为导出的函数签名；`std::vector<double>` 可无复制地隐式构造动态 extent 的 `std::span<const double>`，因此满足原始 vector 调用场景。

```cpp
[[nodiscard]] GEOMETRY_API SCPolygon2d Offset(
    const SCPolygon2d& polygon,
    std::span<const double> perSideDistances,
    SCOffsetOptions2d options = {});

[[nodiscard]] GEOMETRY_API SCPolygon2d Offset(
    const SCPolygon2d& polygon,
    std::span<const double> perSideDistances,
    SCOffsetOptions2d options,
    double epsilon);
```

本方案冻结的公开 API 是 `Offset` 的两个 `SCPolygon2d` 重载，最终 ABI 和符号检查均以 `std::span<const double>` 签名为准；不再额外导出 `std::vector<double>` 专用重载。`std::vector<double>` 仅作为兼容调用来源验证，不把“vector 可传入”表述为“存在 vector 形参的导出函数”。

需求的板/筏板画点流程将偏移结果直接写入 `Shape.WorldPoly`，并丢弃边映射；该场景消费最终区域几何，不依赖源孔的段身份。源孔不使用按边距离，通常按输入几何复制。若直线拓扑重建生成的孔与源孔在 `epsilon` 容差下判为 `Equal`，它们表示同一个空洞，结果只保留一个重建孔，避免重复孔导致无效拓扑。该例外下不承诺源孔的段顺序或原始表示不变，孔几何在 `epsilon` 容差内等价。

现有单一距离版本的接口、实现和语义保持不变。

## 2. 与现有 API 的兼容规则

### 2.1 重载选择

现有入口继续保留：

```cpp
Offset(polygon, double distance, options);
Offset(polygon, double distance, options, epsilon);
```

新增入口只接受 `std::span<const double>`：

```cpp
Offset(polygon, std::span<const double> perSideDistances, options);
Offset(polygon, std::span<const double> perSideDistances, options, epsilon);
```

`std::vector<double>`、`std::array<double, N>` 和 C 数组均可作为 `std::span<const double>` 的调用来源；其中 vector 兼容性只要求源代码调用成立，不要求生成独立的 vector 导出符号。`span` 只在本次同步调用期间使用，函数不得保存其地址或引用。

### 2.2 距离语义

公开参数沿用现有 `Offset(const SCPolygon2d&, double, ...)` 的多边形语义：

- 对外环，正值表示向外扩大，负值表示向内缩小。
- 输入外环为 CCW 或 CW 都必须得到相同的正负语义。
- 每个数组元素只对应外环的一条原始边，不能按顶点序号解释。
- 不根据相邻边距离自动平均、复制、截断或广播。

现有底层线段 Offset 使用左法线，CCW 外环的左侧是区域内部。因此按边实现不能把公开值直接作为底层线段距离，而应先根据外环方向转换为内部有符号距离：

```text
outerIsCcw ? -perSideDistances[i] : perSideDistances[i]
```

这个转换只针对外环，且对每条边使用相同的方向因子。它使按边接口与现有多边形 `Offset` 的正负号约定一致。

老版本 oracle 若使用“底层线段距离”作为输入，测试前必须先将其输入数组转换为本 API 的公开语义；不能把两套符号直接逐项比较。

### 2.3 孔处理

`perSideDistances` 的长度只与 `polygon.OuterRing().SegmentCount()` 比较，孔不消费这组距离。没有拓扑重建孔与源孔重复的情况时，源孔按输入顺序原样复制；不得对源孔调用 `Offset(hole, 0.0)` 或应用外环的距离。

直线外环自相交重建可能从偏移外环中生成与源孔相同的孔。此时需避免把同一个空洞重复加入结果：若纯直线源孔与重建孔经 `Relate(..., epsilon)` 判为 `Equal`，只保留重建孔。两者在该容差下表示同一几何孔，但重建孔的段顺序或原始表示可能不同；调用方不得依赖该重复情形下源孔的段身份。若关系为接触、相交、包含或无法容纳，则返回空多边形，不静默删除真实不同的源孔，也不对源孔做按边偏移。

拓扑重建生成的其他孔属于重建结果，必须保留。完成去重和合并后，对完整结果执行 `IsValid(epsilon)`；无效时返回空 `SCPolygon2d`。

## 3. 输入校验和失败契约

新增实现统一通过一个内部实现函数收口，两个公开入口只负责补充默认容差：

```cpp
static SCPolygon2d OffsetPolygonPerSideImpl(
    const SCPolygon2d& polygon,
    std::span<const double> perSideDistances,
    SCOffsetOptions2d options,
    double epsilon);
```

按边输入不能经过会改变边序的归一化，因此不得调用 `NormalizePolygonByLines` 或其他会删除重复点、改变分段数量或改变段顺序的输入重建函数。

必须依次检查：

1. `epsilon > 0` 且为有限值。
2. `polygon.IsValid(epsilon)` 为真。
3. 外环闭合且 `SegmentCount() >= 3`。
4. `perSideDistances.size() == outerRing.SegmentCount()`。
5. 每个距离值均为有限值。
6. `options.miterLimit` 为有限值；其小于 1 时沿用现有逻辑按 1 处理。
7. 外环每个段均可被识别为当前支持的 `Line` 或 `Arc`。

任何一项失败均返回 `SCPolygon2d{}`。长度不匹配必须返回空几何，不允许 assert、异常、越界访问或静默修正。

长度校验必须基于原始 `OuterRing()` 完成，并在应用距离前完成。

## 4. 实现分层

### 4.1 公共入口

在 `Include/Core/Offset.h` 中：

- 增加 `<span>` 头文件。
- 在现有 `SCPolygon2d Offset(...)` 声明旁增加两个按边重载。
- 不修改 `SCOffsetOptions2d` 的字段和布局，避免影响现有按值传递接口的 ABI。
- 不增加 `std::vector<double>` 专用导出重载，避免形成重复 API 和额外 ABI 表面。

在 `Source/Core/Offset.cpp` 中：

- 新增默认容差入口，转发到显式 `epsilon` 入口。
- 新增按边内部实现。
- 保持所有已有单一距离入口的代码路径不变。

### 4.2 距离访问和公共连接逻辑

现有单一距离 `BuildOffsetVertices` 保持不变，避免本次功能改动改变已有 `Offset(double)` 的退化行为。按边实现新增独立的内部路径，统一使用以下数据：

```text
source segment i
source direction i
source normal i
effectiveDistances[i]
offset segment i
```

按边实现可以复用现有的 `LeftNormal`、`IntersectLines`、`Offset(line, ...)`、`Offset(arc, ...)` 和有限值检查，但不得把混合正负距离强行塞入依赖单一 `distance` 的 `SelectBestOffsetPolygon` 或 `RecoverOffsetSemanticFlip`。

## 5. 直线外环算法

### 5.1 距离与边的映射

对外环按 `SegmentAt(i)` 遍历，`i` 的范围为 `[0, SegmentCount())`。第 `i` 个段使用 `effectiveDistances[i]`，并保持原始段的方向、起点和终点顺序。

纯直线外环通过以下内部函数按“逐边偏移、逐顶点连接”处理：

```cpp
SCPolyline2d OffsetLinePolylinePerSide(
    const SCPolyline2d& ring,
    std::span<const double> effectiveDistances,
    const SCOffsetOptions2d& options,
    double epsilon);
```

该函数的输入必须是闭合、纯直线外环，且 `effectiveDistances.size() == ring.SegmentCount()`；失败时返回闭合但为空的 `SCPolyline2d`。处理步骤如下：

1. 使用 `Offset(const SCLineSegment2d&, effectiveDistances[i], epsilon)` 生成每条独立偏移线段。
2. 在相邻偏移线段的支撑线之间求交。
3. 求交成功且未超过斜接上限时，将相邻偏移线段的端点截断或延长到同一个斜接点，并按原边顺序重新构造线段。
4. 求交失败或超过上限时，先按相邻 `effectiveDistances` 的关系选择回退：若两侧距离在 `epsilon` 内相等，按现有 `BuildOffsetVertices` 的回退点规则生成单个连接点；仅当该回退点分别与两条偏移线段端点均在 `epsilon` 内时才省略连接段，否则按该回退点重建相邻线段。若两侧距离不等，端点已在 `epsilon` 内连续时不插入连接线，否则保留各自端点，并在两端之间插入一条 bevel 合成连接线。
5. 闭合环的最后一条边和第一条边使用同一套连接逻辑。
6. 检查所有输出段首尾连续、坐标有限且每个实际输出段长度大于 `epsilon`；已在 `epsilon` 内连续而未插入的连接段不参与长度检查，其他任一条件失败时返回空折线。

按边结果内部使用 `std::vector<std::shared_ptr<ISCSegment2d>>` 组织。miter 连接可能改变相邻偏移线段的端点，bevel 连接会增加合成线段；合成连接线不消耗 `perSideDistances` 中的元素。

### 5.2 斜接限制

普通 line-line 连接使用：

```text
maxJoinDistance = max(
    abs(effectiveDistances[prev]),
    abs(effectiveDistances[next]))
    * max(1, options.miterLimit)
```

只有当交点有效，且交点到原顶点的距离不超过 `maxJoinDistance` 时，才使用 miter 连接；该判定不区分相邻距离是否相等。相邻 `effectiveDistances` 在 `epsilon` 内相等时，仅在求交失败或斜接超限后的回退阶段复用现有 `BuildOffsetVertices` 的 `BlendedNormalDirection` 和限长规则；相邻距离不等时，回退阶段使用两条偏移线端点之间的显式 bevel 段。对于相邻距离均在 `epsilon` 内为零且两端点已连续的情况，直接省略连接段，原顶点只作为两段端点的重合位置，不新增回退点。任何非零距离回退都不能把通常不在两条偏移线上的原顶点作为回退点。

对于两条支撑线重合、平行、近似平行或距离符号相反而无法形成唯一交点的情况，进入第 5.1 节第 4 步的回退阶段；相邻距离均在 `epsilon` 内为零时按第 5.2 节的零距离例外直接省略连续连接段。除此之外，相邻距离相等时使用 `BuildOffsetVertices` 的回退点，相邻距离不等时使用 bevel 连接，若两端点已在 `epsilon` 内连续则不生成 bevel 段。实际生成的 bevel 段必须有限且长度大于 `epsilon`，否则返回空多边形。

### 5.3 结果和拓扑修复

先由偏移线段和合成连接线构造闭合 `SCPolyline2d`，再执行以下顺序：

1. 直接将偏移外环与源孔组装；如果结果有效，直接返回。
2. 如果直线外环发生自相交，调用 `BuildMultiPolygonByLinesWithDiagnostics` 进行分裂和闭环重建，并显式使用以下选项：
   将单个 `offsetOuter` 包装为单元素 `SCMultiPolyline2d` 作为输入。
   ```cpp
   SCPolygonBuildOptions2d buildOptions;
   buildOptions.autoClose = false;
   buildOptions.autoExtend = false;
   buildOptions.allowFakeEdges = false;
   buildOptions.removeBranches = false;
   ```
   按边偏移路径已经生成了闭合边界，拓扑器不得自动补边、延长边或创建虚假边。
   在上述选项下，拓扑器实现必须在第二次 `SubdivideRawSegments` 和随后的 `RemoveDuplicateSegments` 完成后、任何 `PruneDanglingSegments` 之前重新统计线网度数；当 `allowFakeEdges == false && removeBranches == false` 时，若此时存在悬空端点，必须直接返回失败结果，不得调用 `PruneDanglingSegments` 删除悬空边，只有悬空端点数为零时才能进入候选环提取。
3. 调用返回后先检查输入诊断 `diagnostics.danglingEndpointCount == 0`；该值大于零时直接返回空多边形。`diagnostics.danglingEndpointCount` 继续只表示输入线网诊断，不承载分割和去重后的内部计数；后处理悬空端点使用拓扑器内部临时计数，并在上一条规定的位置检查。严格模式发现后处理悬空端点时必须在候选环提取前返回空结果，不接受拓扑器内部对悬空边的删除。随后要求 `usedAutoClose == false`、`usedAutoExtend == false`，不执行分支清理重试，且重建结果恰好包含一个有效 `SCPolygon2d`；从该结果复制 `OuterRing()` 和全部 `HoleAt(i)` 作为 `offsetOuter` 与 `generatedHoles`。多个不相连结果或无法在不修补边界的前提下重建时，直接返回空多边形。
4. 保留重建候选自身生成的孔，再按第 7 节的判定顺序追加源孔。
5. 对追加后的完整结果执行 `SCPolygon2d::IsValid(epsilon)`；如果仍有未按跨集合 `Equal` 规则消解的重复孔、孔相交、落在外环外或结果不唯一，返回空多边形。

不能复用 `SelectBestOffsetPolygon(source, candidates, distance, epsilon)` 和 `RecoverOffsetSemanticFlip`，因为这两个函数依赖一个全局 `distance >= 0` 判断外扩/内缩；按边距离允许同时出现正负值，不存在可以代表整条外环的全局方向。

`BuildMultiPolygonByLinesWithDiagnostics` 只用于纯直线外环。它会把曲线段按端点转换为直线，含弧段路径不得进入该修复分支。

## 6. 含弧段外环算法

### 6.1 逐段偏移

只要外环包含 `Arc`，不能使用只读取 `VertexAt()` 的直线拓扑重建作为主路径，因为当前 `BuildMultiPolygonByLines` 会把曲线段转换为端点之间的直线，导致弧段被静默替换为弦。

含弧段路径新增内部函数：

```cpp
SCPolyline2d OffsetSegmentPolylinePerSide(
    const SCPolyline2d& polyline,
    std::span<const double> effectiveDistances,
    const SCOffsetOptions2d& options,
    double epsilon);
```

遍历每个原始段：

- `Line`：调用现有 `Offset(const SCLineSegment2d&, double, double)`。
- `Arc`：调用现有 `Offset(const SCArcSegment2d&, double, double)`。
- 其他段类型：返回空折线。

每个偏移段均使用自己的距离。相邻偏移段端点不在 `epsilon` 内连续时，插入连接 `SCLineSegment2d`；闭合环的最后一段和第一段也执行同样的连接。连接线属于合成段，不消耗 `perSideDistances` 中的元素。

### 6.2 弧段连接和结果策略

含弧段路径保留 `SCArcSegment2d`，不经过 `BuildMultiPolygonByLines`。弧段连接不强行生成改变曲线端点的 miter，而是使用偏移段真实端点之间的 bevel 连接。

`options.miterLimit` 在含弧段路径中用于限制 bevel 连接风险。对于需要插入的连接线，使用以下长度上限：

```text
bevelLength <= max(abs(effectiveDistances[prev]), abs(effectiveDistances[next]))
    * max(1, options.miterLimit)
```

当两端点已在 `epsilon` 内连续时不生成连接线；实际 `bevelLength` 超出上限时返回空多边形，不静默生成超长连接线。纯 line-line 连接仍按第 5.2 节执行 miter 或 bevel。该路径的公共契约是保留每个源段的几何支持关系和段类型，不以最终 `Line` 段总数作为契约；测试不得仅因实现对共线或连续的线段进行内部组织调整而失败。

构造曲线外环后执行：

1. 外环闭合性检查。
2. `SCPolyline2d::IsValid(epsilon)` 检查。
3. `SCPolygon2d(offsetOuter, sourceHoles).IsValid(epsilon)` 检查。

如果含弧段偏移后发生无法在保留弧段的前提下处理的自相交，返回空多边形；禁止为了返回结果而静默将弧段离散成弦。

## 7. 孔和结果组装

统一使用一个结果组装函数：

```cpp
SCPolygon2d AssembleOffsetPolygon(
    SCPolyline2d offsetOuter,
    std::vector<SCPolyline2d> generatedHoles,
    const SCPolygon2d& source,
    double epsilon);
```

组装要求：

1. `offsetOuter` 必须满足 `IsClosed()`、`IsValid(epsilon)` 且 `SegmentCount() >= 3`。
2. `generatedHoles` 来自直线拓扑重建时必须保留；没有重建孔时为空。
3. `source.HoleAt(i)` 按原顺序复制为候选源孔，不调用 `Offset(hole, 0.0)`，也不对孔应用 `perSideDistances`。若没有与重建孔重复，该源孔原样加入结果。
4. 合并 `generatedHoles` 和源孔时，按以下固定顺序判定：
   - 对每个源孔，先检查其首点是否位于 `offsetOuter` 内部；不在内部时返回空多边形。
   - 对源孔与重建孔中仅含 `Line` 段的待比较孔环，分别构造成无孔临时 `SCPolygon2d` 后调用现有 `Relate(const SCPolygon2d&, const SCPolygon2d&, epsilon)`；若为 `PolygonContainment2d::Equal`，认为两者在该容差下是同一个孔，只保留重建孔。该去重可能改变输出孔的段顺序或原始表示，但不改变其 `epsilon` 容差下的孔几何语义；若为 `Touching`、`Intersecting`、`FirstContainsSecond` 或 `SecondContainsFirst`，返回空多边形。含 `Arc` 段的孔环不调用该按顶点关系接口。
   - 对源孔之间、重建孔之间执行同样的纯直线关系预检查；这些同一集合内的 `PolygonContainment2d::Equal` 视为重复孔并返回空多边形。源孔与重建孔的 `Equal` 仅按上一条规则保留重建孔。含弧孔环的边界相交、重叠或嵌套交由最终 `SCPolygon2d::IsValid(epsilon)` 判定，失败时返回空多边形。
   - 只有互不相交且互不包含的孔才加入最终孔列表，并保持重建孔在前、源孔按输入顺序追加的稳定顺序。
5. 构造 `SCPolygon2d(offsetOuter, holes)`。
6. 用 `IsValid(epsilon)` 检查外环、孔位置和整体拓扑；必要时再用 `Validate(result, epsilon)` 确认正式多边形校验通过。
7. 检查失败时返回空多边形。

全零距离也走按边路径；在没有重建孔去重的通常路径中，应保留输入外环段类型和源孔内容。若重建孔与源孔在 `epsilon` 内判为 `Equal`，仍按本节规则只保留重建孔。不能通过调用现有统一距离 `Offset(polygon, 0.0)` 间接实现，因为那会改变孔的处理路径。

## 8. 文件修改清单

### 8.1 必改文件

| 文件 | 修改内容 |
|---|---|
| `Geometry: Include/Core/Offset.h` | 引入 `<span>`；新增两个 `SCPolygon2d Offset` 声明
| `Geometry: Source/Core/Offset.cpp` | 新增按边入口、输入校验、方向距离转换、直线逐段偏移、弧段逐段偏移、连接策略、结果组装和拓扑失败处理
| `Geometry: Source/Core/SCPathOps.cpp` | 在严格选项下补充分割和去重后的悬空端点检查，禁止在未允许修复时调用 `PruneDanglingSegments` 删除悬空边；保留现有默认修复路径
| `Geometry: UnitTests/Capabilities/Geometry2d/TestOffset.cpp` | 增加按边 API 的单元测试，复用现有 Offset 测试夹具和断言风格
| `Geometry: UnitTests/Capabilities/Geometry2d/TestShapesPathOpsPolygon.cpp` | 扩展直接调用 `BuildMultiPolygonByLinesWithDiagnostics` 的严格模式回归，验证后处理悬空边被拒绝且默认修复行为保持不变
| `Quantity: Docs/SCGeometry-OffsetPerSide需求.md` | 需求规定源孔按原几何复制；本方案结合板/筏板最终只消费区域几何的场景，补充源孔与拓扑重建孔在 `epsilon` 内 `Equal` 时保留一个重建孔的去重例外，具体语义见第 2.3 节和第 7 节
| `Quantity: Docs/Design/UI/建模功能/筏板与板/筏板基础四种绘制方式实施方案.md` | 已同步为 `Offset` 多边形按边重载，保持业务距离数组的边序和正负号说明一致

### 8.2 不修改文件

- 不修改 `SCOffsetOptions2d` 的字段和布局。
- 不修改现有单一距离 `Offset`、`OffsetToMultiPolygon`、`OffsetWithMapping` 的公开签名和实现路径。
- 不扩展 `SCMultiPolygon2d` 的按边接口。
- 不新增 `SCPolyline2d` 的公开按边接口；弧段和直线折线只作为多边形外环的内部实现路径。
- 不修改 CMake；现有 Offset 源文件和测试目标已经属于当前构建目标。

## 9. 测试设计

测试只验证公开契约和几何结果，不依赖老版本实现细节作为运行时依赖。

### 9.1 API 和输入校验

1. `std::vector<double>` 可以直接传入按边重载。
2. `std::array<double, N>` 可以通过 `std::span` 传入。
3. 距离数量少于或多于外环段数时返回空多边形。
4. 空数组、NaN、正无穷和负无穷距离返回空多边形。
5. `epsilon <= 0` 或非有限时返回空多边形。
6. 无效外环、非闭合外环和少于三条边的外环返回空多边形。
7. `options.miterLimit` 为 NaN 或无穷时返回空多边形；为小于 `1` 的有限值时按 `1` 处理。

### 9.2 直线外环

1. 无孔矩形四边使用相同距离时，与现有 `Offset(polygon, distance)` 的顶点、面积和方向一致。
2. 无孔纯直线外环在锐角、近似平行和斜接超限场景使用统一距离时，按边实现的外环连接点、bevel 回退结果和失败条件与现有 `Offset(polygon, distance)` 一致；非等距场景仅在求交失败或斜接超限时按本方案的显式 bevel 规则验证。
3. 仅两条边使用非零距离时，其余边的支撑线保持不变；端点允许因相邻顶点连接策略调整。
4. 同一外环同时出现正负距离时，各边分别满足其公开距离语义，不使用全局外扩/内缩判断。
5. 外环为 CW 时，正值仍然向外；反转外环方向进行等价性测试时，必须同时反转距离数组的边索引映射。
6. 某一边距离为零时，该边仍参与相邻连接计算，不能被删除或复制。
7. 全零距离和连续共线边的相邻偏移端点已在 `epsilon` 内连续时，不插入零长度 bevel 段，结果不得因此返回空多边形。
8. 非零距离的平行边、近似平行边和斜接超限时使用 bevel 或返回空多边形，不得回退到原顶点伪造偏移；零距离且端点连续时遵循第 5.2 节的例外规则。
9. 偏移后自相交的凹多边形进入直线拓扑修复路径；按边偏移集成测试使用固定 CCW 凹六边形 `(0,0)->(6,0)->(6,2)->(2,2)->(2,6)->(0,6)->(0,0)`，固定 `epsilon = 1e-9`、`perSideDistances = {-5, 0, 0, 0, 0, 0}`、`options.miterLimit = 1.0`，对应 `effectiveDistances = {5, 0, 0, 0, 0, 0}`；偏移外环形成自相交，公开 `Offset(...)` 调用只能断言最终返回空多边形，不直接断言内部候选数量或候选相接关系。另在 `TestShapesPathOpsPolygon.cpp` 中保留两组独立的 `SCPathOps` 固定线网回归 fixture：第一组加入两条完全重复的开放线段 `(0,0)->(1,0)`，再加入闭合三角形 `(0,0)->(0,1)->(1,1)->(0,0)`；输入诊断必须断言 `diagnostics.danglingEndpointCount == 0`，首次去重后 `(1,0)` 成为度数为 1 的悬空端点，严格选项下结果必须为空多边形且不得通过删除该线段返回三角形，默认修复选项仍应能删除悬空支段并重建三角形。第二组专门验证分割后的去重检查，使用四条开放线段 `(0,0)->(4,0)`、`(2,0)->(6,0)`、`(0,0)->(2,0)`、`(4,0)->(6,0)`；输入诊断必须为零悬空端点，首次去重不得删除线段，第二次 `SubdivideRawSegments` 完成后，重合子段经 `RemoveDuplicateSegments` 去重，最终形成端点 `(0,0)` 和 `(6,0)` 为度数 1 的悬空链，严格选项下必须在 `PruneDanglingSegments` 前返回空多边形。两组 fixture 均不得通过新增公共诊断字段暴露后处理计数。

### 9.3 孔和弧段

1. 使用不触发拓扑重建的有孔多边形按边偏移外环，源孔数量、段类型和坐标保持不变；测试 fixture 至少包含一个含 `Arc` 段的源孔，并断言其圆心、半径、起止角和 sweep 未改变。
2. 外环偏移后无法容纳原孔时返回空多边形，不删除孔。
3. 拓扑重建产生的孔必须保留；与源孔在 `epsilon` 内判为 `Equal` 时只保留重建孔，与源孔接触、相交或包含关系冲突时返回空多边形。
4. 含直线和弧段的外环逐段使用对应距离。
5. 弧段半径因偏移变为无效时返回空多边形。
6. 含弧段的有效结果仍保留弧段，不被线性重建转换为弦。
7. 使用固定的 `Line`-`Arc` 外环 fixture：先固定 `epsilon = 1e-9`，断言输入 `polygon.IsValid(epsilon)` 且外环方向为 CCW；`Line` 为 `(0,0)->(10,0)`；`Arc` 的圆心为 `(15,5)`、半径为 `sqrt(50)`、起始角为 `-3*pi/4`、扫掠角为 `pi/2`，随后连接 `(20,0)->(20,20)->(0,20)->(0,0)` 闭合；`perSideDistances = {4, -4, 0, 0, 0}` 且 `options.miterLimit = 1.0` 时，对应两段 `effectiveDistances = {-4, 4}`，测试断言连接端点距离大于 `epsilon` 且约为 `7.39`，并大于 `maxJoinDistance = 4.0`，预期返回空多边形。发生无法保留弧段的自相交时同样返回空多边形。
8. 使用同一 `Line`-`Arc` 外环 fixture 验证成功路径：固定 `epsilon = 1e-9`，输入外环有效且为 CCW，`perSideDistances = {0, 1, 0, 0, 0}`，`options.miterLimit = 4.0`；预期结果有效且包含 1 个 `Arc`，弧段半径为 `sqrt(50) + 1`。结果必须保留 4 条源 `Line` 各自对应的偏移几何支持关系，并满足预期偏移距离和端点容差；弧段两端需要的合成连接线应可识别，长度约为 `1.0` 且均不超过 `4.0`。测试不固定最终 `Line` 段总数，但不得因内部线段组织调整而丢失源 `Line` 的有效偏移部分。该用例必须同时断言按边距离分别作用于直线和弧段，不能只断言结果有效。

### 9.4 回归和尺度

1. 无孔多边形全零距离的结果与输入外环一致；没有发生重建孔去重时，有孔多边形的源孔保持不变。
2. 正方形、矩形、凹多边形在不同坐标尺度下使用显式 `epsilon` 得到稳定结果。
3. 现有所有单一距离 Offset 测试继续覆盖原代码路径，按边测试不得修改其预期。
4. 老版本 oracle 对比前，先将老版本底层距离转换为本 API 的公开正负号语义；比较应使用几何容差，不要求输出边索引一致。

## 10. 验收标准

满足以下条件后才可进入业务接入：

1. `Offset.h` 公开接口可以被安装包消费者直接包含并调用。
2. `std::vector<double>` 调用不发生额外的业务层复制要求。
3. 距离数组与外环原始段序严格一一对应，长度错误稳定返回空几何。
4. 正负语义与现有多边形 `Offset` 一致，且与外环方向无关。
5. 孔不会被按边数组误处理，也不会在失败时静默丢失。
6. 直线环的自相交修复不依赖单一全局距离符号。
7. 直线退化连接使用明确的 miter 或 bevel 规则，不使用不在偏移线上的原顶点；统一距离时遵循现有 `BuildOffsetVertices` 的回退点规则，非等距场景仅在求交失败或斜接超限的回退阶段使用显式 bevel。
8. 弧段结果不会被当前线性拓扑器静默降级为弦，并且连接风险受 `miterLimit` 约束。
9. 多个不相连结果不会被静默压缩成一个 `SCPolygon2d`。
10. 现有 Offset、OffsetToMultiPolygon 和 OffsetWithMapping 行为不变。
11. 需求文档、业务方案和测试中的 API 名称及符号语义已同步。
12. 完成代码审查、文档核对、Debug 构建及相关单元测试后，方可进入业务接入。

## 11. 业务调用约定

业务层按外环原始段顺序构造距离数组：

```cpp
const std::size_t edgeCount = candidate.OuterRing().SegmentCount();
std::vector<double> perSideDistances(edgeCount, 0.0);

// perSideDistances[i] 使用“向外为正、向内为负”的公开语义。
const SCPolygon2d result = Geometry::Offset(candidate, perSideDistances);
```

业务层不得依赖结果边数与输入边数相同，也不得把合成的连接段反向映射成输入段。当前 API 只返回几何结果，不返回边索引映射。
