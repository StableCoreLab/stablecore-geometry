# SCGeometry G-13 配对多边形轮廓封闭三角网格实施方案

## 1. 目标与边界

提供与业务无关的几何入口：输入按环序排列且一一对应的顶、底二维轮廓及绝对高程，生成一个封闭三角网格，并证明其几何与拓扑满足契约。该能力服务于顶、底边界 XY 不同的闭合实体，包括筏板边坡和变截面几何。

本方案只涉及 `SCPoint2d`、高程数组、`SCPolygon2d`、`TriangleMesh` 和几何容差；不引入筏板、EdgeInfo、Placement、GeometryData、Quantity 等领域对象，不负责从业务参数推导轮廓，也不定义持久化格式。实现沿用现有模块边界，不增加第三方依赖。

## 2. 现有能力与实现选择

仓库已有能力：

- `SCPolygon2d`、`SCPolyline2d` 和 `Validate` 可表示并校验无孔二维轮廓。
- `TessellateAndTriangulatePolygon` 提供拓扑验证及确定性三角化；`Triangulate` 可作为纯直边轮廓的三角索引入口。
- `TriangleMesh` 提供顶点与三角形索引存储及三角形基础有效性检查。
- `IsClosedTriangleMesh`、`IsManifoldTriangleMesh`、`IsConsistentlyOrientedTriangleMesh` 可验证网格的边关联拓扑。

上述网格检查不证明三角形表面在三维空间中没有自交，也不能单独证明输入顶、底环的配对位置正确。因此 G-13 入口必须另行执行配对轮廓及构造实体自交验证；不能把拓扑闭合等同于实体有效。现有 API 若经实现核对后能完整覆盖其中某一步，可直接复用，并由 G-13 验收用例证明其契约，不重复实现。公开 `Validate` 的阈值和状态语义不作为 G-13 契约的替代；只有经核实的内部预算版核心同时满足本方案的面积阈值、证明状态和共享工作计数要求时，才可复用其算法。

## 3. 建议公开接口

新增 `Include/Core/PairedPolygonMesh3d.h` 与对应 `Source/Core/PairedPolygonMesh3d.cpp`。正式命名可在实现时与现有命名习惯核对，建议类型与入口如下：

```cpp
struct SCPairedPolygonMeshInput3d
{
    std::vector<SCPoint2d> topBoundary{};
    std::vector<double> topElevations{};
    std::vector<SCPoint2d> bottomBoundary{};
    std::vector<double> bottomElevations{};
};

enum class SCPairedPolygonMeshState
{
    InvalidInput,
    HasResult,
    Unknown
};

enum class SCPairedPolygonMeshFailure
{
    None,
    InvalidTolerance,
    MismatchedVertexCount,
    InvalidElevationCount,
    NonFiniteInput,
    DegenerateBoundary,
    SelfIntersectingBoundary,
    OppositeWinding,
    DegenerateSolid,
    CapTriangulationFailed,
    DegenerateFace,
    SelfIntersectingSolid,
    InvalidMeshTopology,
    UnsupportedGeometry,
    NoProof,
    Unrepresentable,
    WorkBudgetExceeded
};

struct SCPairedPolygonMeshResult3d
{
    SCPairedPolygonMeshState state{SCPairedPolygonMeshState::InvalidInput};
    SCPairedPolygonMeshFailure failure{SCPairedPolygonMeshFailure::None};
    bool payloadValid{false};
    TriangleMesh mesh{};
};

[[nodiscard]] GEOMETRY_API SCPairedPolygonMeshResult3d
BuildPairedPolygonTriangleMeshWithStatus(
    const SCPairedPolygonMeshInput3d& input,
    const SCGeometryTolerance3d& tolerance = {},
    std::size_t maxWork = 1'000'000);
```

也可将顶、底轮廓和高程分别作为 `std::span` 入参，避免调用方为输入包装类型分配；若采用 span，结果类型仍按值返回，公开头直接包含其成员所需头文件。距离退化使用 `distanceEpsilon`。面积退化采用尺度相关阈值：二维闭环的面积阈值为 `distanceEpsilon × perimeter`；三角形以 `|cross(b-a,c-a)| ≤ distanceEpsilon × maxEdgeLength` 判为容差内退化。相等按退化处理，计算阈值和面积时采用向外包围；无法证明大小关系时返回 `Unknown`。两侧比较均使用同一向外包围或精确符号判定；区间跨越阈值且无法证明时返回 `Unknown + NoProof`。`distanceEpsilon=0` 时仅按精确退化判定。`angleEpsilon` 不参与本入口的面积判定。`maxWork` 必须大于零。容差非法时返回 `InvalidInput`，不回退默认值或钳制；预算为零时返回 `Unknown + WorkBudgetExceeded` 且不暴露载荷。所有依赖浮点误差界、精确展开或向外包围的证明，均要求 `double` 为 IEC 60559 binary64、舍入模式为 `FE_TONEAREST`、次正规数按渐进下溢处理且未启用 FTZ/DAZ，并满足所用 `std::fma` 的正确舍入要求。首次执行这些证明前必须检查运行时浮点环境；架构相关的 FTZ/DAZ 状态无法检查或证明前置条件不满足时，返回 `Unknown + NoProof`，不进入证明路径。实现若临时调整浮点控制状态，须在所有返回路径恢复调用方原状态；不得留下环境副作用。

`InvalidInput` 表示已证明输入违反契约；`Unknown` 表示有效性或自交结论无法证明、数值不可表示或算法不支持。两类失败都设 `payloadValid=false` 并返回空 `mesh`。只有 `HasResult` 才设 `payloadValid=true`。不得返回部分网格，也不得静默修复、删点、移动顶点或更改调用方对应关系。

## 4. 输入契约与预校验

1. 顶、底顶点数相等且不少于三个；各自高程数组长度与对应顶点数完全相等。
2. 所有 XY 坐标、高程及容差均为有限值，容差满足既有类型的有效性规则。
3. 各轮廓按隐式闭合的简单直边环解释。已证明的零长边、相邻重复点、自交/接触及面积不大于第 3 节退化阈值时，返回 `InvalidInput` 并给出对应失败原因。面积与阈值比较无法证明严格大于时，返回 `Unknown + NoProof`，不得将数值不确定归类为非法输入。若相邻共线分段合法，保留它们及其输入索引，不做隐式合并。
4. 顶、底轮廓的有向面积符号必须相同。两者可同为顺时针或同为逆时针；绕序相反时明确返回 `OppositeWinding`。
5. 索引 `i` 表示顶、底轮廓中同一对应边界位置。入口只验证可验证的结构约束及构造结果，不推断或重新匹配对应点。若无法证明侧面构造满足有效实体条件，则失败或返回 `Unknown`，不能自动重新配对。
6. 顶底同绕序但起点可能不同。调用方契约要求相同索引已经对应；实现不得单独旋转一侧来“修复”配对。确定性规范化只能对两侧同时施加相同的循环移位，并按顶面 XY 字典序最小顶点确定起点；简单环的顶点互异，因此该选择唯一。不得据此改变或推断调用方提供的对应关系。

## 5. 确定性规范化和网格生成

处理顺序固定如下：

1. 创建单次调用共享的剩余工作计数器，所有计费点在执行对应工作前扣减；扣减失败立即返回 `Unknown + WorkBudgetExceeded` 并清空结果。统一计费单位定义为：任何循环每检查或生成一个输入、中间或输出记录计 1，嵌套循环按实际访问的内层记录逐项计费，不对循环入口另收费；每次调用一个几何谓词另计 1；精确二进制有理数运算每访问一个整数 limb 计 1，每复制一个有理数按其分子和分母 limb 数计费；每写出一个最终网格顶点或三角形计 1。固定上限的标量运算不另计。所有随输入规模或精度增长的循环都必须逐项扣费，不能只在外层扣一次。无预算入口的既有 `Validate`、`Triangulate`、`TriangleMesh::IsValid` 和 `MeshOps` 不得直接置于该计数器之外调用；G-13 的 exact rational 谓词必须绑定同一个计数器；轮廓验证须走接收同一计数器的内部路径，并按本方案的面积阈值及证明状态分类。将所复用算法的内部核心改为接收同一个计数器，既有公开入口继续通过不设限的兼容包装调用。这样计数规则同时约束轮廓验证、三角化、网格拓扑验证和精确谓词内部工作。预算版路径中的边、三角形及候选记录按索引字典序处理，不使用 `unordered_*` 的迭代顺序。在同一实现、相同算法版本及相同且已检查的浮点环境下，相同输入和 `maxWork` 必须得到相同计数及状态；浮点环境不满足第 3 节前置条件时，均按 `Unknown + NoProof` 处理。
2. 对同绕序的两环统一规范为逆时针。若原输入为顺时针，顶、底环及其高程必须一起按保持配对的方式反向；不得只反向 XY 序列。
3. 对配对序列作相同循环移位，按顶面 XY 坐标的字典序最小顶点选取规范起点。有效简单环不存在重复顶点，因此该起点唯一；顶面顶点、高程、底面顶点和高程必须整体同步移位。不得独立旋转某一侧。相同配对输入仅因共同起点轮换时，规范序列必须相同。
4. 按规范环分别构造顶、底 `SCPolygon2d` 并调用可中断的内部预算版耳切三角化。预算版复用 `Triangulate` 的候选遍历及择耳顺序；环有效性检查中的每个边对、每个候选耳及其内部顶点检查均按第 1 步计费，扣费失败即停止。现有公开 `Triangulate` 没有预算入口，不得直接调用后再按结果三角形数估算工作量。公开 `Triangulate` 的签名和行为保持不变。三角化结果必须引用预期的边界顶点，且对同一规范化轮廓稳定。
5. 网格顶点按固定布局输出：底环顶点 `B[0..n-1]`，随后顶环顶点 `T[0..n-1]`，不合并 XY 相同但 Z 不同的顶点，不做焊接。
6. 三角形严格分三段追加：底盖、顶盖、侧面。顶、底盖分别使用各自轮廓的三角剖分；顶盖三角形按逆时针 XY 投影方向映射至三维，底盖对其自身三角剖分的每个三角形反向。两侧三角剖分不要求存在逐三角形对应关系。非水平盖面保留各自顶点的绝对高程，禁止压平。
7. 侧面按边界索引 `i=0..n-1` 顺序输出。边 `i` 到 `j=(i+1)%n` 固定沿对角线 `B[i]—T[j]` 拆分为 `(B[i], B[j], T[j])`、`(B[i], T[j], T[i])`。该顺序对应逆时针平面环的外向侧面方向。不得依赖 map、unordered 容器或随机顺序生成输出。
8. 先完成网格几何、闭合、顶点与边流形及实体自交检查；这些结论不依赖整体面朝向。失败时立即清空网格并返回对应状态。
9. 再相对规范化后的首个底面顶点 `B[0]` 计算有向体积 `Σ det(a-r,b-r,c-r)/6`，其中 `r=B[0]`，`(a,b,c)` 按三角形当前索引顺序取值。将存储的 binary64 坐标转换为精确二进制有理数后累加行列式；只有精确符号运算完成时才采纳体积符号。正体积定义为外向，负体积时交换每个三角形的第 2、3 个索引，保持三角形列表位置和侧面拆分对角线不变。若体积精确为零，返回 `InvalidInput + DegenerateSolid`；若符号无法证明或运算不可表示，返回 `Unknown + NoProof`。此步骤只规范整体面绕序，不移动、删减或重配几何顶点。
10. 最后再次验证一致定向，并确认有向体积为正。任一步失败均清空结果网格。
## 6. 结果验证

### 6.1 网格结构与方向

通过接收共享计数器的内部验证核心验证三角索引、重复索引及退化三角形，再分别验证闭合、边流形和一致定向；不得调用不计费的公开包装后再估算工作量。既有 `TriangleMesh::IsValid` 与 `MeshOps` 公开入口保持行为兼容。`IsManifoldTriangleMesh` 只检查边关联，另须验证每个顶点的 link 是单一连通闭环；或者由生成拓扑的构造证明该性质，并以结构断言覆盖。验证网格恰有一个连通分量；本构造应由单一简单边界环和两片连通盖面保证该性质。检查输出三角形只使用 `2n` 个预期顶点，且三角顺序满足第 5 节固定布局。若现有验证函数的容差行为不足以满足 G-13 契约，应在本 API 内补充必要检查，不修改既有函数的既有语义。

### 6.2 几何退化和自交

检查所有盖面和侧面三角形按第 3 节定义的尺度相关阈值非退化；坐标与容差先转换为精确二进制有理数，包围盒直接比较存储坐标的精确次序。对所有三角形对按 `(较小三角形索引, 较大三角形索引)` 字典序枚举；每一对在包围盒过滤前先按第 1 步扣 1 单位。用由存储坐标极值构成的三维包围盒排除确定分离的三角形对，其余对直接以 `CurveRegionNumerics::Rat` 对存储的 binary64 坐标执行精确 `orient3d` 和有理数求交；整数 limb 超过既有 4096-word 上限或精确运算不可完成时返回 `Unknown + NoProof`。双方共面时，按对方平面法向绝对分量最大轴选择投影轴（并列按 x、y、z 顺序），用精确 `orient2d` 符号和交叉相乘的有理参数比较判定三角形交集；非共面时先精确检查两平面法向量的叉积；若为零，再以精确 `orient3d` 符号证明另一三角形严格位于该平面一侧，并将该对分类为分离；若法向量叉积非零，则将该叉积作为公共交线方向，选择其绝对值最大的坐标分量作为交线参数轴，并列时按 x、y、z 顺序取首个；对各三角形的边与对方平面求精确有理交点，再按该坐标参数比较两个闭区间。无法证明所属分支或分离关系时返回 `Unknown + NoProof`。分类结果必须明确为分离、仅有预期共享单纯形、非预期点/线段接触、非共面线段穿越或共面正面积重叠。若两三角形按顶点索引共享边，只允许交集精确等于该边；若仅共享一个索引顶点，只允许交集精确等于该点；无共享索引时只允许分离。坐标相同但索引不同的顶点不算预期拓扑共享。精确交集超出当前谓词支持范围时返回 `Unknown + NoProof`。首期采用上述有序二次枚举，禁止依赖无序容器顺序。每次过滤谓词调用、精确谓词调用、有理数运算及比较，以及其内部整数 limb 访问和有理数复制均按第 1 步规则扣费；预算耗尽返回 `Unknown + WorkBudgetExceeded`，不返回部分网格。测试覆盖非共面穿越、交线方向分量绝对值并列时的非共面相交、非共面平行平面分离、共面分离/接触/重叠、共享边与共享顶点的合法接触、仅坐标相同但索引不同的接触，以及同一侧面两三角形、盖面与侧面和非相邻侧面。

实体自交校验若无法可靠区分接触、重叠和穿越，应返回 `Unknown + NoProof`；已证明产生非预期相交时返回 `InvalidInput + SelfIntersectingSolid`。不能把 `IsClosedTriangleMesh`、`IsManifoldTriangleMesh` 或一致定向检查当作自交证明。首期若对某类退化接触或数值范围不能提供证明，应在支持边界中明确列出并 fail closed。

## 7. 失败分类和不变式

| 情形 | 状态 | 载荷 | 说明 |
|---|---|---|---|
| 所有输入与输出验证通过 | `HasResult` | 有效完整网格 | 结果满足确定性、单连通、闭合、顶点与边流形、一致定向、正有向体积及无自交契约 |
| 数组长度不匹配、非有限值、轮廓自交/退化、反向绕序或已证构造退化/自交 | `InvalidInput` | 空 | 携带明确失败原因，不修复输入 |
| 三角化失败、数值判定不确定、自交无法证明、预算耗尽或当前实现不支持 | `Unknown` | 空 | 携带 `NoProof`、`WorkBudgetExceeded`、`UnsupportedGeometry` 或具体失败原因 |
| 容差非法 | `InvalidInput` | 空 | 不回退到默认值，也不钳制 |
| 工作预算为零或耗尽 | `Unknown` | 空 | 原因为 `WorkBudgetExceeded` |

必须始终满足：`payloadValid == (state == HasResult)`；失败结果中的 `mesh` 为空。在同一实现、相同且已检查的浮点环境下，以相同规范化输入、容差和 `maxWork` 重复调用时，状态、失败原因及载荷逐项相等；成功结果的顶点数值、顶点顺序、三角形索引及三角形顺序逐项相等。

## 8. 修改文件与构建登记

实现时限定在以下直接相关文件：

- 新增 `Include/Core/PairedPolygonMesh3d.h`。
- 新增 `Source/Core/PairedPolygonMesh3d.cpp`。
- 在 `Source/Core/Triangulation.cpp`、`Source/Brep/MeshOps.cpp` 和 `CurveRegionNumerics::WorkBudget` 中，为三角化、网格验证和精确有理数谓词增加接收共享计数器的内部路径；公共 API 继续通过兼容包装保持既有签名和行为，新入口统一走可计费核心，避免遗漏或重复算法。
- 在 `CMakeLists.txt` 登记公开头和源文件。
- 更新公开聚合头（仅当现有公开能力约定要求聚合导出）。
- 新增对应的 Geometry 能力测试，并按仓库要求登记测试源。
- 更新 `docs/质量/几何能力矩阵.md`、`docs/质量/测试能力覆盖.md` 及相关公开使用说明。

若实现确认已有正式 API 已完整满足 G-13，则不新增重复入口；应在该能力矩阵和验收记录中列明可直接组合的 API、每个 API 所承担的证明项及验收证据。

## 9. 验收用例

1. 三角形、凸多边形和凹多边形，顶底 XY 相同；验证网格有效且拓扑闭合、流形、一致定向、无自交。
2. 顶底 XY 不同、非水平盖面、各顶点高程不同的代表性坡面；逐边核对对应关系、固定对角线、侧面朝外和三段三角形顺序。
3. 对同一轮廓同时提供顺时针和逆时针输入；配对环及高程一起规范后，输出逐项一致。同时轮换顶、底配对序列的共同起点，规范化结果逐项一致。反向绕序输入明确拒绝。
4. 对相同输入重复构造，顶点及三角形索引顺序逐项一致；覆盖顶面 XY 字典序排序及共同起点轮换。
5. 顶底点数不一致、高程长度不匹配、少于三个顶点、相邻重复点、零长边、零面积、自交轮廓、非有限 XY/Z 及非法容差，验证明确失败且载荷为空。
6. 构造退化侧面、退化盖面、侧面扭曲、反向整体绕序、零有向体积或实体自交样本；验证可证明情形的明确失败、无法证明情形的 `Unknown`，且均不返回部分网格。另用同一几何的全三角形反向版本核对有向体积规范化后的面方向。
7. 代表性筏板边坡轮廓验证每条侧面四边形由 `B[i]—T[(i+1)%n]` 固定拆分，三角形按底盖、顶盖、边序输出。
8. 使用 `IsClosedTriangleMesh`、`IsManifoldTriangleMesh`、`IsConsistentlyOrientedTriangleMesh` 或等价正式验证接口检查每个成功结果；另验证顶点 link、正有向体积，并单独执行几何自交验收，避免仅凭边拓扑通过。覆盖输入扫描、边界检查、耳切搜索、相交谓词和预算耗尽路径；按固定计费规则验证临界预算下状态可复现，所有耗尽结果均为 `Unknown` 且载荷为空。另在非 `FE_TONEAREST` 及可用平台启用 FTZ/DAZ 的环境下验证证明路径返回 `Unknown + NoProof`，并确认调用前后的浮点控制状态一致。

## 10. 交付边界

Geometry G-13 交付的判断依据是正式入口和上述几何、拓扑、确定性验收全部通过，且 Quantity 所需的输入范围可由该契约表达。Geometry 只承诺接收已建立的一一对应轮廓并验证所构造网格；筏板边坡参数映射、GeometryData 协议及 Quantity 接入分别由其所属规范验收。本方案不代表这些业务侧工作已完成。
