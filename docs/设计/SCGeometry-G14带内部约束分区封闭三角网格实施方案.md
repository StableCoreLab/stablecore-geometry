# SCGeometry G-14 带内部约束分区的封闭三角网格实施方案

## 1. 目标与边界

新增与业务无关的三维网格构造能力：调用方提供一个无洞简单闭合外环、其内部约束线构成的平面分区，以及分区每个面片逐节点定义的顶面和底面 Z 值；Geometry 验证输入拓扑并生成确定性的封闭三角网格。

本能力服务于具有内部分界和高程跳变的通用几何。输入仅表达二维节点、边、面及各分区侧的三维顶/底节点数据。不得引入 Slab、EdgeInfo、厚度、边坡类型、筏板类型、Quantity 参数或任何业务推导公式。调用方负责算出 XY/Z；Geometry 负责验证、三角化、拼接和实体有效性证明。G-13 `SCPairedPolygonMeshInput3d` 与入口保持兼容，G-14 使用独立类型和入口。

成功结果必须完整、闭合、连通、流形、一致定向且无自交。失败或证明不足时返回结构化状态，不携带可提交的部分网格。相同输入在同一算法版本和运行环境下必须产生完全相同的顶点与三角形顺序。

## 2. 现有能力与实现选择

本库已有 `TriangleMesh`、二维多边形拓扑校验、简单多边形三角化、G-13 配对多边形网格构造及网格闭合/流形/一致定向检查。可复用其几何类型、结果状态风格、工作预算和已验证的内部谓词核心；G-13 的调用方契约、输入类型及固定网格布局不因 G-14 改动。

G-14 的区域面片由调用方明确给出边界环，算法不从任意线段集合中猜测分区，也不自动修复交叉、缺口或重叠。每个面片单独三角化，所有明确的面片边界边和内部约束边都必须保留为输出网格边。这样可复用经过校验的简单环三角化核心，不需要另行推导多边形分区或引入第三方约束三角剖分依赖。

G-13 的“每个外环索引恰有一组顶/底点”不适用于内部边两侧具有不同高程的情况。G-14 应按“面片侧”存储顶/底节点：同一平面 XY 节点可在相邻面片拥有不同 Z，不同 Z 必须保留为不同网格顶点；即使 XYZ 相同，也只有在拓扑拼接证明它们应共享时才合并索引。内部界面由两个相邻面片侧的数据共同构造。

## 3. 建议公开接口

建议新增 `Include/Core/PartitionedPolygonMesh3d.h` 与 `Source/Core/PartitionedPolygonMesh3d.cpp`。公开头直接包含 `<cstddef>`、`<vector>`、`Export/GeometryExport.h`、`Geometry3d/TriangleMesh.h`、`Types/Geometry2d/SCPoint2.h` 和 `Types/Geometry3d/SCGeometryTypes3d.h`；声明置于 `Geometry` 命名空间，导出类型与函数按本库 `GEOMETRY_API` 约定标记。类型名和字段可在实现时按库内命名核定，接口语义建议如下：

```cpp
struct SCPartitionedPolygonMeshFace3d
{
    // 指向全局平面节点表；按简单闭合环顺序排列，不重复首节点。
    std::vector<std::size_t> boundary{};

    // 与 boundary 同长度，表示该面片这一侧逐节点的绝对 Z。
    std::vector<double> topElevations{};
    std::vector<double> bottomElevations{};
};

struct SCPartitionedPolygonMeshInput3d
{
    std::vector<SCPoint2d> planarVertices{};
    std::vector<SCPartitionedPolygonMeshFace3d> faces{};
};

enum class SCPartitionedPolygonMeshState
{
    InvalidInput,
    HasResult,
    Unknown
};

enum class SCPartitionedPolygonMeshFailure
{
    None,
    InvalidTolerance,
    EmptyInput,
    InvalidIndex,
    DuplicatePlanarVertex,
    UnusedPlanarVertex,
    InvalidBoundary,
    DegenerateBoundary,
    SelfIntersectingBoundary,
    InvalidPartitionTopology,
    InvalidSharedEdgeOrientation,
    OverlappingPartitionFaces,
    NonManifoldPartition,
    IncompleteOuterCoverage,
    DegenerateFace,
    InvalidElevationCount,
    NonFiniteInput,
    TopBottomIntersection,
    DegenerateInterface,
    SelfIntersectingSolid,
    DegenerateSolid,
    InvalidMeshTopology,
    DisconnectedSolid,
    UnsupportedGeometry,
    NoProof,
    Unrepresentable,
    WorkBudgetExceeded
};

struct SCPartitionedPolygonMeshResult3d
{
    SCPartitionedPolygonMeshState state{SCPartitionedPolygonMeshState::InvalidInput};
    SCPartitionedPolygonMeshFailure failure{SCPartitionedPolygonMeshFailure::None};
    bool payloadValid{false};
    TriangleMesh mesh{};
};

[[nodiscard]] GEOMETRY_API SCPartitionedPolygonMeshResult3d
BuildPartitionedPolygonTriangleMeshWithStatus(
    const SCPartitionedPolygonMeshInput3d& input,
    const SCGeometryTolerance3d& tolerance = {},
    std::size_t maxWork = 1'000'000);
```

`SCPartitionedPolygonMeshFailure` 使用 G-14 独立枚举，避免扩大或改变 G-13 已发布失败契约。至少能区分：非法容差、空/不完整输入、索引越界、无效或退化外环、面片自交、面片重叠/缺口、非唯一邻接、内部边方向不一致、未完全覆盖外环、分区退化、高程非有限、顶底交叉、界面退化、自交实体、无效网格拓扑、数值不可证明、算法不支持和工作预算耗尽。不得为了共享枚举而改变 G-13 已发布类型布局。

输入按值只读处理。调用方无需提供 Z 连续性；相邻面片对应边的顶/底高程可以不同，差值由 Geometry 明确构造为竖直界面。接口不接收单位、厚度或业务语义；Z 与 XY 使用调用方一致的坐标单位。

## 4. 输入拓扑契约

### 4.1 平面分区

1. `planarVertices` 中每个节点必须是有限二维坐标；每个面片 `boundary` 至少三个有效索引，索引不得越界，且该面片内部不得重复引用同一节点。
2. 每个面片表示一个隐式闭合、无孔的简单直边环。该面片环内部已证明的零长度边、自交、非相邻边接触、面积退化和重复/重叠边均拒绝；不同面片之间以相反方向引用同一条完整边是合法共享边。不得自动删点、合并边或移动节点。输入只读保留；内部可按第 5 节生成同步重排边界索引与侧高程的规范化工作副本。
3. 所有面片必须位于同一个无洞简单闭合外环内部，面片内部互不重叠，面片并集恰好覆盖外环。允许面片边界共边；共边必须由两个面片以相反方向引用。外环边只能由一个面片引用，内部边必须恰由两个面片引用。其他边关联数均非法。
4. 面片边只允许在其共享端点处相交。未被拓扑声明为共享边或共享节点的几何交点、T 形接触、边重叠、越界、缺口、内部重叠和未覆盖区域均拒绝。算法不得自动插入交点或把交叉约束线拆分成新拓扑。
5. 全部面片边构成的外边界必须只有一个简单闭环；约束网络必须与外环组成连通的面片邻接结构。孤立面片、悬挂边和未被任何面片引用的平面节点均拒绝。
6. 面片内部可以是凹多边形；多个面片共同构成的整体可包含任意非交叉约束分区。首期每个面片为单一简单环，不支持面片洞或整体外环洞；洞不是可由覆盖整个外环的面片分区表达的内容，含洞输入必须拒绝。
7. 全部面片边界保留为网格约束边。三角化只能在面片内部增加对角线，不得跨越面片边界或改变分区拓扑。

### 4.2 顶底节点数据

1. 每个面片的 `topElevations` 和 `bottomElevations` 长度必须分别等于该面片边界节点数；每一项对应相同位置的平面节点。
2. 同一面片内，同一平面节点只有一个顶高程和一个底高程。相邻面片各自拥有其边界侧高程，允许在共享约束边上不连续；若连续则仍分别作为面片侧数据输入，输出是否共享三维索引由确定性拼接阶段决定。
3. 每个面片内的顶面和底面由其确定性平面三角剖分定义分段线性插值；边界高程不足以单独确定非共面多边形内部的唯一曲面，因此三角剖分属于输入语义的一部分。内部耳切选择固定为：从规范化环起点开始按当前环序扫描，取第一个满足谓词的耳，移除其中心节点后从新环起点重新扫描；末三角形按当前环序输出。该规则及预算版谓词的算法版本冻结后，改变算法版本须同步更新能力版本和确定性验收。除第 5 节界面事件同步插入的边界节点外，面片内部不新增 XY 节点；内部高度只由最终规范三角片内的边界顶点线性插值。
4. 输入所有 XY、Z、容差必须有限。每个三角化顶面、底面三角片不得退化；顶底面不得在面片内部相交或重合。顶底高差在每个平面三角形内作线性插值，因此第 5 条的逐节点正厚度条件保证三角片内部也严格为正；容差内退化或无法证明时按状态契约返回失败。
5. 对每个面片，顶面高程必须在每个边界节点严格高于底面高程；结合同一三角剖分内的线性插值，可保证整个面片顶底顺序不翻转。内部约束边两侧各自的顶、底高程按边参数 `t∈[0,1]` 线性插值。边内高度线交叉须纳入 `(t,z)` 截面 arrangement 并精确分割；只有能证明分割后外露界面简单、非退化且拓扑唯一时才可成功，已证明导致非流形或自交的输入拒绝，无法证明时返回 `Unknown`。
### 4.3 容差与数值判定

距离、零长边和面片有效性沿用 G-13 的 `SCGeometryTolerance3d` 语义。长度不大于 `distanceEpsilon` 的边视为退化；二维环按面积阈值 `distanceEpsilon × perimeter` 判定，三角形按 `|cross(b-a,c-a)| <= distanceEpsilon × maxEdgeLength` 判定退化；内部竖直界面三角形使用同一三维尺度阈值。面积、交点次序及退化边界优先用 G-13 的精确 binary64 谓词证明，不以普通浮点比较替代。`distanceEpsilon=0` 时只拒绝精确退化；`angleEpsilon` 不参与本 API 的几何分类，但整体容差仍须通过 `SCGeometryTolerance3d::IsValid()`。严格不等式无法证明时返回 `Unknown + NoProof`，不把数值不确定归类为输入非法。

## 5. 确定性生成流程

所有阶段使用同一调用级工作预算。对遍历节点、边、面、三角形及候选对的循环逐项计费；几何谓词调用和精确数值运算按 G-13 预算版内部核心的规则计费。扣费失败立即停止并返回 `Unknown + WorkBudgetExceeded`，结果不暴露任何部分网格。不得通过调用无预算公开算法后按输出数量估算工作量。

1. **校验基础输入。** 校验容差及输入有限性、数组长度、索引、面片边界和最小规模。非法值返回 `InvalidInput`，不修改输入。不同节点索引若具有完全相同 XY 坐标则拒绝，不能靠坐标焊接掩盖重复拓扑节点。
2. **校验并规范面片环。** 在所有边界索引、数组长度及有限性已通过基础检查后，为每个面片构造无向预键：将环上 `(XY,topZ,bottomZ)` 元组序列分别按正向/反向及所有循环起点展开，取字典序最小序列；按预键排序后检查零长度边、面积退化、自交及逐节点 `topZ > bottomZ`。随后按 XY 字典序规范化平面节点表并建立旧索引到新索引的确定映射；所有面片边界同步重映射。依据已证明的有向面积统一环方向为逆时针，并同步调整对应顶/底 Z 数组；起点固定为该环 XY 字典序最小节点。有效面片再以规范化环的 XY 序列及顶/底 Z 元组组成最终面片键，供后续处理排序。
3. **规范面片顺序并建立邻接。** 使用第 2 步生成的最终面片键按字典序排序；等价输入因此不受面片输入顺序、环起点和输入绕序影响。对每条无向边使用规范化节点索引 `(minVertexIndex,maxVertexIndex)` 作为稳定键，记录有向引用及所属面片。按第 4.1 节验证边关联数、方向、连通性与覆盖关系。外环从唯一边界边图中按字典序选择起始节点并稳定遍历，校验为单一简单闭环。
4. **验证平面覆盖。** 使用有预算的精确/鲁棒二维谓词检查非相邻边关系、面片重叠、外环覆盖及面片并集。可利用共享边拓扑作局部证明，但必须证明所有边只在声明的共享拓扑处相交且邻接面位于共享边两侧。无法证明覆盖或唯一分区时返回 `Unknown + NoProof`；已证明输入违规时返回 `InvalidInput` 与具体失败类别。
5. **预处理内部界面 arrangement。** 对每条内部共享边按规范面片键排序两侧；参数 `t` 固定从规范化平面节点索引较小的端点指向较大的端点。将边参数 `t` 与高程 `z` 组成截面，对两侧由线性顶/底函数围成的侧面区域求有向 overlay；按对称差 `A Δ B` 保留只被一侧覆盖的区域；被 A、B 同时覆盖且方向相反的重叠区域抵消，不进入实体外壳。隔离全部交点、共线重叠端点和端点接触，精确计算对应边参数。Arrangement 顶点按精确 `(规范边键,t,z)` 去重；用于平面边界细分的参数按 `(规范边键,t)` 去重并排序，`t=0/1` 复用既有端点节点，不创建重复 XY 节点。将每个唯一事件参数插入共享边两侧的面片边界，并按各自的线性顶/底函数计算侧高程。任何新增点均需同步进入相关面片顶、底边界，保证后续盖面三角片与截面网格使用同一拓扑节点。插点后的规范边界及其后续三角剖分共同定义该面片最终的分段线性顶/底曲面；不承诺保留未插点时另一种可能的三角剖分所定义曲面。已证明输入分区或实体非法时返回 `InvalidInput`；结论因数值或能力不足而无法证明时返回 `Unknown + NoProof`，不继续生成网格。
6. **细化边界并三角化面片。** 以插入 arrangement 事件后的面片环为边界，按规范面片顺序调用可中断、共享预算的内部简单多边形三角化核心。原始约束段可细分为共线子边，但这些子边必须构成该约束段的连续网格边链；不得有三角形跨越约束线。固定候选遍历和择耳次序。
7. **生成顶底盖面。** 每个面片只生成一次平面三角剖分，并将同一组 XY 三角索引用于顶盖和底盖。顶盖按 CCW 平面绕序映射为正 Z 法向，底盖反向；不得将非水平盖面压平。所有 arrangement 插入点的 Z 按所属面片的输入边段线性插值求值；最终面内曲面由插点后的规范环及其确定性三角剖分定义。
8. **生成外周侧面和内部界面。** 对唯一外环边，按外环 CCW 顺序连接其顶、底边界节点，并沿 `Bottom[i]—Top[j]` 固定对角线拆分；三角形绕序朝外。对内部共享边，将第 5 步所得有向 overlay 结果拆成不重叠的外露多边形单元并确定性三角化。每个新截面三角形复用相关面片侧的边界节点；原始约束边及其细分边链必须保留。无法证明截面分割、区域抵消或边界唯一性时返回 `Unknown + NoProof`。
9. **规范顶点与三角形顺序。** 顶点按稳定类别和拓扑键输出：规范平面节点对应的面片侧顶/底节点、arrangement 事件节点及必要的截面节点；类别内按面片键、边键、参数和端点方向排序。对每条内部共享边及每个唯一边界参数 `t`，若两侧顶高程曲线整段相同，则对应顶面节点必须合并为同一索引；底高程曲线整段相同则对应底面节点也必须合并。整段相同以两端点存储 Z 均相等判定。若曲线仅在隔离的 `t` 处相交，只合并拓扑来源记录明确相接且 XYZ 经规范舍入后相同的对应节点。不同 Z 的同 XY 节点保持不同索引；不同面/顶底节点不能仅凭坐标偶然相等而全局焊接。通过拓扑来源建立等价类，并将合并结果同步用于盖面和界面三角形索引。每个等价类的排序键为其全部成员来源元组按字典序排序后的完整序列；元组字段固定为 `(节点类别, 面片键, 原始/派生平面节点键, 边键, 精确 t, 精确 z, 顶/底角色)`，不使用并查集代表元或首次访问次序。按等价类键排序后写出唯一顶点。三角形按顶盖、底盖、外周侧面、内部界面的固定分段追加，各段内按规范面片/边/单元键排序。
10. **拼接并验证完整网格。** 顶盖、底盖、外周侧面和内部界面组成单一闭合边界。按 G-13 已有契约检查索引、退化三角形、闭合、边流形、顶点 link 流形、恰有一个连通分量、一致定向及全网格无非预期自交。使用精确二进制有理数相对首个规范底面顶点计算有向体积；零体积返回 `InvalidInput + DegenerateSolid`，无法证明体积符号返回 `Unknown + NoProof`。若有向体积为负，返回 `InvalidInput + InvalidMeshTopology`；不得整体反转三角形来掩盖顶盖、底盖或侧面的绕序错误。成功结果必须有正有向体积。合法共享边和共面相邻三角形只允许拓扑预期的接触；其他重叠、穿越或不同索引的非预期接触均拒绝。验证阶段继续使用同一调用预算。
11. **发布结果。** 只有全部步骤通过后才返回 `HasResult`、`payloadValid=true`、`failure=None` 和完整网格。其余任一步骤均清空网格并返回 `InvalidInput` 或 `Unknown`。必须满足 `payloadValid == (state == HasResult)`。

## 6. 内部界面拓扑细则

内部约束边两侧的盖面分别在该边形成顶边界，底面分别形成底边界。连续区域的侧面片在拼接时方向相反，应相互抵消；两侧高程不连续时，只有一侧覆盖的截面区域形成真实外露竖直面。需保留的是两个区域的对称差 `A Δ B`，例如高度区间 `[0,10]` 与 `[5,15]` 的重叠 `[5,10]` 抵消，外露部分为 `[0,5]` 和 `[10,15]`。这个运算是两个有向侧面区域的 overlay 与相反覆盖抵消，不是简单把顶边和底边连成一个四边形，也不是二维区域并集的外轮廓。

对共享边端点 `p0,p1`，两侧数据为 `topA0/topA1`、`bottomA0/bottomA1`、`topB0/topB1`、`bottomB0/bottomB1`。在竖直截面坐标 `(t,z)` 中，A、B 各自的侧面由顶、底线段围成有向四边形。令 `s=+1` 表示该 CCW 面片对共享边的有向引用从规范低索引端点指向高索引端点，`s=-1` 表示反向。`s=+1` 时截面四边形按 `bottom(t=0) → bottom(t=1) → top(t=1) → top(t=0)` 定向；`s=-1` 时完全反转该环。合法共享边的两面片引用相反，因此其截面方向符号相反；输出 overlay 单元继承唯一覆盖侧的符号，映射为三维三角形后保持该绕序。求其确定性平面 arrangement，按每个 arrangement 单元判断 A、B 的覆盖及方向；同一单元若两侧覆盖方向相反则抵消，仅被 A 或 B 单侧覆盖（即属于 `A Δ B`）则按该侧方向保留。所有 overlay 坐标使用精确有理值排序；每个保留单元先生成方向无关的规范键：将其环转为 CCW，以 `(t,z)` 字典序最小顶点为起点，完整顶点序列构成环键；按环键字典序处理。输出三角形时恢复该单元所属侧面区域的有向绕序。单元内耳切沿规范 CCW 环从起点扫描并取首个有效耳，移除后从新起点重扫，再按所属侧方向定向三角形。一个单元有多个边界环、洞环或非流形 arrangement 时，首期统一返回 `Unknown + UnsupportedGeometry`，不得拼成伪简单环。

Arrangement 产生的交点可能落在顶边或底边的线段内部。先用精确/鲁棒数值求其 `(t,z)`，再按正确舍入转换成有限 binary64；同一拓扑点全流程复用同一存储坐标。转换误差须有界于调用容差，且基于实际存储坐标的最终网格仍须完整通过所有拓扑和自交证明；无法证明误差界或证明结果时返回 `Unknown + Unrepresentable` 或 `Unknown + NoProof`。必须先把其 `t` 参数作为分点插入两侧面片的平面边界，并同步在线性顶/底数据中求值，再执行顶底盖三角化。否则截面界面会使用盖面边界上没有的 T 形顶点，导致网格边关联不闭合。通过这一同步细分，界面与盖面在相同 XYZ 和相同顶点索引处接合；不同高度仍保持不同索引，不得容差焊接。

所有截面边界交点、重叠共线段和端点接触均使用稳健二维谓词确定排序及覆盖侧。已证明输入导致自交、零厚度或非流形实体时返回 `InvalidInput`；无法证明交点次序、覆盖抵消或闭合性时返回 `Unknown + NoProof`。不得以任意对角线掩盖自交或以容差静默合并不同高度。
## 7. 状态、失败与数值契约

| `failure` | 固定条件 | 状态 | 载荷 |
|---|---|---|---|
| `None` | 全部构造及网格验证通过 | `HasResult` | `payloadValid=true`，完整网格 |
| `InvalidTolerance` | 容差不满足 `SCGeometryTolerance3d` 有效性契约 | `InvalidInput` | `payloadValid=false`，空网格 |
| `EmptyInput` | 面片表或平面节点表为空 | `InvalidInput` | 同上 |
| `InvalidIndex` | 面边界索引越界 | `InvalidInput` | 同上 |
| `DuplicatePlanarVertex` | 不同节点索引具有完全相同 XY | `InvalidInput` | 同上 |
| `UnusedPlanarVertex` | 平面节点未被任何面片边界引用 | `InvalidInput` | 同上 |
| `InvalidBoundary` | 面片边界少于三个不同节点、节点索引在环内重复或边界结构不能解释为闭环 | `InvalidInput` | 同上 |
| `DegenerateBoundary` | 边界含零长度边或面积在退化阈值内 | `InvalidInput` | 同上 |
| `SelfIntersectingBoundary` | 单个面片边界自交或非相邻边接触 | `InvalidInput` | 同上 |
| `InvalidPartitionTopology` | 出现未声明的跨面相交、T 形接触、悬挂边或不一致的边面邻接 | `InvalidInput` | 同上 |
| `InvalidSharedEdgeOrientation` | 两个相邻面片以相同方向引用共享边 | `InvalidInput` | 同上 |
| `OverlappingPartitionFaces` | 两个面片内部存在已证明的正面积重叠 | `InvalidInput` | 同上 |
| `NonManifoldPartition` | 一条无向边被三个或更多面片引用 | `InvalidInput` | 同上 |
| `IncompleteOuterCoverage` | 外边界不是唯一简单闭环，或面片并集未覆盖该闭环内部 | `InvalidInput` | 同上 |
| `InvalidElevationCount` | 顶/底高程数组长度与面片边界不相等 | `InvalidInput` | 同上 |
| `NonFiniteInput` | XY 或 Z 含 NaN/无穷值 | `InvalidInput` | 同上 |
| `TopBottomIntersection` | 已证明任一节点顶高程不高于底高程，或面内顶底相交 | `InvalidInput` | 同上 |
| `DegenerateFace` | 盖面或外侧三角片退化 | `InvalidInput` | 同上 |
| `DegenerateInterface` | 已证明截面 overlay 产生零面积非法界面或折叠 | `InvalidInput` | 同上 |
| `SelfIntersectingSolid` | 已证明输出实体发生非预期自交 | `InvalidInput` | 同上 |
| `DegenerateSolid` | 精确有向体积为零 | `InvalidInput` | 同上 |
| `InvalidMeshTopology` | 生成网格未闭合、非流形、退化、面方向不一致，或有向体积已证明为负（整体朝内） | `InvalidInput` | 同上 |
| `DisconnectedSolid` | 生成网格有多个连通分量 | `InvalidInput` | 同上 |
| `UnsupportedGeometry` | arrangement 或三角化落在当前明确不支持的拓扑类别 | `Unknown` | `payloadValid=false`，空网格 |
| `NoProof` | 数值/拓扑谓词无法证明所需结论 | `Unknown` | 同上 |
| `Unrepresentable` | 必需中间量或输出坐标不能以满足容差及拓扑证明的有限 binary64 表示 | `Unknown` | 同上 |
| `WorkBudgetExceeded` | `maxWork==0` 或共享预算耗尽 | `Unknown` | 同上 |

失败优先级由构造流程的阶段顺序决定，§7 表格只定义 `failure` 到状态的映射，不另行覆盖流程顺序。各阶段依次检查：

1. **基础输入阶段：**先 `InvalidTolerance`，再 `maxWork==0`、`EmptyInput`、`InvalidElevationCount`、`NonFiniteInput`、`InvalidIndex`、`DuplicatePlanarVertex`、`UnusedPlanarVertex`、`InvalidBoundary`；按输入记录顺序完成不依赖几何证明的检查。
2. **面片局部阶段：**按无向预键顺序检查零长度边、面积退化、单面自交，再检查该面所有边界节点的顶底严格次序。顶底正差为线性插值，故此条件排除面内顶底相交；任何可直接判定的顶底冲突均在平面分区证明或 arrangement 返回 `Unknown` 之前被发现。盖面三角片退化只能在最终细化三角剖分后按后续阶段检查。
3. **平面分区阶段：**按规范无向边键检查 `NonManifoldPartition`、`InvalidSharedEdgeOrientation`；再按规范边对检查 `InvalidPartitionTopology`、`OverlappingPartitionFaces`；最后验证 `IncompleteOuterCoverage`。几何谓词无法证明时立即返回 `Unknown + NoProof`，不进入依赖分区成立的后续阶段。
4. **界面与三角化阶段：**按规范共享边键、再按该边的精确事件参数顺序处理 overlay；已证明界面退化先于该边的 `UnsupportedGeometry`，数值不可表示返回 `Unrepresentable`，其余证明不足返回 `NoProof`。成功完成 overlay 后细化边界并三角化；按规范面片及三角形键检查盖面/界面退化。工作预算一旦耗尽即返回 `WorkBudgetExceeded`。
5. **输出网格阶段：**依序检查三角形退化、闭合/边与顶点流形/一致定向、连通分量、实体自交、有向体积。零体积映射 `DegenerateSolid`，负体积映射 `InvalidMeshTopology`；不得整体翻转绕序。各阶段内部所有无序输入均先用已定义的规范键排序后处理。

失败或证明不足时立即停止；不继续运行依赖前序成功条件的阶段。所有失败结果必须清空网格并满足 `payloadValid=false`；成功必须满足 `payloadValid=true` 且 `failure=None`。

G-14 的稳健谓词、精确 binary64 运算及浮点环境前置条件沿用 G-13 的已实现契约。若内部三角化、覆盖判定、界面相交或网格自交检查无法提供所需证明，返回 `Unknown + NoProof`。不得以固定采样、AABB、普通 epsilon 猜测或局部验证替代全网格有效性证明。

相同规范化输入和 `maxWork` 必须获得相同状态、失败类别和工作计数；规范化还须保证面片顺序、环起点/绕序及平面节点表顺序变化不改变成功载荷。
## 8. 文件与测试登记

实现阶段预计修改或新增以下直接相关文件：

- 新增 `Include/Core/PartitionedPolygonMesh3d.h`；
- 新增 `Source/Core/PartitionedPolygonMesh3d.cpp`；
- 复用或扩展 `Source/Core/Detail/TriangulateContours2d.*`、预算版三角化和网格验证内部核心；扩展时保持已有公开入口签名和行为不变；
- 扩展 `Source/Brep/MeshOpsBudget.h` 与 `Source/Brep/MeshOps.cpp` 的预算版网格拓扑结果，使其区分拓扑无效、拓扑有效但不连通、有效连通和预算耗尽；G-13 兼容路径仍将“不连通”映射为既有无效结果，G-14 映射为 `DisconnectedSolid`，所有路径共用调用预算；
- 在 `CMakeLists.txt` 登记公开头及实现文件；
- 按现有公开能力约定更新 `Include/Geometry.h` 聚合导出、公开头独立包含清单和包消费者检查；
- 新增 `UnitTests/Capabilities/Geometry3d/TestPartitionedPolygonMesh3d.cpp` 并登记；
- 更新 `docs/质量/几何能力矩阵.md`、`docs/质量/测试能力覆盖.md` 及公开使用说明。

测试覆盖至少包括：

1. 单一面片等价于简单外环封闭网格，以及矩形二分区、凹分区、多级分区和多内部约束边；
2. 相邻面片顶/底高度完全连续、仅顶面跳变、仅底面跳变、顶底同时跳变、边内高度线交点及高度区间不相交；核对 `A Δ B` 外露区域、重叠区域抵消、内部竖直界面及盖面/界面的边关联；其中 `[0,10]` 与 `[5,15]` 必须保留 `[0,5]`、`[10,15]` 并排除 `[5,10]`；
3. 平面节点表重排、面片乱序、各面片起点轮换及环绕序变化后，规范化输出逐项一致；重复调用输出顶点和三角形顺序逐项一致；
4. 外环缺口/多环、内部约束越界、自交、重叠、T 形交点、边重复、方向相同的共享边、面片重叠、空洞覆盖、孤立面片、悬挂边和未使用节点；
5. 面片自交/退化、重复点、零长边、面积容差边界、顶底面相交/重合/翻转、内部界面自交/折叠/零面积；
6. 非有限 XY/Z、错误高程长度、越界索引、非法容差、工作预算零值和临界耗尽；
7. 输出约束边保留、顶底盖绕序、界面方向、闭合、边与顶点流形、恰有一个连通分量、自交分类和失败时无部分载荷；
8. 公开头可独立包含，聚合头可包含，包消费者可调用导出函数并读取失败状态。
9. 组合失败输入验证固定优先级：非法容差+零预算返回 `InvalidTolerance`；合法容差+零预算+越界索引返回 `WorkBudgetExceeded`；重复节点+未使用节点返回 `DuplicatePlanarVertex`；零长边+面积退化返回 `DegenerateBoundary`。
10. 多个输出条件并存时按 §7 阶段顺序返回；负有向体积返回 `InvalidMeshTopology` 而不整体翻转，零体积返回 `DegenerateSolid`；不连通网格单独返回 `DisconnectedSolid`。

遵守仓库离线协作约束：实现阶段只修改源码、CMake 与中文文档；不得编译、运行程序、测试或其他工具，不得修改生成目录。本文档设计的验收用例用于后续实现验收，不代表本次文档任务已执行测试。

## 9. 与业务层及 G-13 的接入边界

Quantity 负责从筏板或其他业务参数计算分区节点 XY、逐面片侧顶/底绝对 Z，并将显式面片边界转换为 G-14 输入。Geometry 不解释截面类型、边坡公式、厚度语义或业务属性，也不持有或持久化 Quantity 对象。

G-13 继续服务于顶底各一条配对简单外环的输入。只有存在内部约束分区或共享边两侧高程不连续时，调用方才使用 G-14。两入口均输出通用 `TriangleMesh`，但各自输入拓扑契约独立；G-14 不通过拼装多次 G-13 调用代替分区邻接验证和内部界面生成。

在 G-14 公开 API、支持边界、失败类别、预算语义、确定性排序及 GeometryData 持久化契约冻结前，依赖该能力的 Quantity 实体建模继续保持阻塞。业务剖面和坐标样例只引用 Quantity 主方案，不在本文复述或重定义。
