# SCGeometry G-16 通用闭合多面体布尔运算实施方案

## 1. 目标与范围

本文承接外部需求 `D:\code\stablecore\Quantity-02\Docs\Design\Geometry\SCGeometry能力差距需求.md` 中的 G-16，定义 Geometry 仓库内 `UnionBodies`、`IntersectBodies` 与 `DifferenceBodies` 扩展为一般闭合平面多面体 CSG 的实施方案。

本项复用 `Include/Core/BodyBoolean.h` 的正式入口和 `BodyBooleanResult3d` 结果结构，覆盖 `PolyhedronBody` 与 `SCBrepBody`。输入限制为有效、闭合、单 shell、流形、平面支撑面和直线边界的多面体；允许非凸形体、任意朝向及面环含孔。并集、交集和差集统一进入通用平面多面体 CSG 内核，使三个操作共享相同的共面、接触、拓扑验证和数值失败规则；这会扩展 `IntersectBodies` 的支持范围，但保留现有函数签名和原已支持场景的结果语义。并集和交集结果可由多个闭合连通体组成；差集也可多体或为空。

本方案不扩展到曲线边、非平面支撑面、多 shell 输入，也不引入外部 CSG 依赖。任务按仓库离线约束执行：只修改直接相关源码、CMake 和文档，不构建、不运行程序或测试，不写生成目录。

## 2. 当前代码基础与缺口

`Core/BodyBoolean.h` 已提供三种运算的双重入口、`BodyBooleanOptions3d`、`BodyBooleanResult3d` 和 `GetBodyBooleanCapabilities3d()`。当前 `BodyBooleanIssue3d` 只有 `None`、`InvalidInput`、`UnsupportedOperation`；失败结果的 `body`、`bodies` 为空且 `producedEmptyResult` 为 false。空集是成功运算结果，必须通过 `producedEmptyResult == true` 表达。

`Source/Core/BodyBoolean.cpp` 已有输入闭合流形检查、边端点一致检查、平面支撑检查、直线边检查、Polyhedron 到 BRep 的转换，以及等价体、包围盒分离、轴对齐盒和非共面凸体求交分支。当前 `TryBuildBooleanSolid` 假设单个凸体且面无孔，不能承担一般非凸 CSG。能力边界记录于 `docs/审查整改/H5布尔运算能力边界.md`。

`SCBrepBody` 可以容纳多个 shell；本方案仍要求每个输入只有一个 shell，但输出按连通实体分量组织。一个输出 `SCBrepBody` 可包含一个外边界 shell 及一个或多个表示内腔的嵌套 shell；`BodyBooleanResult3d::bodies` 为多个互不连通的实体分量各保存一个 `SCBrepBody`。因此“输入不支持多 shell”不限制输出实体表达内腔。

## 3. 公开契约

### 3.1 入口与选项

继续使用：

```cpp
UnionBodies(first, second, options);
IntersectBodies(first, second, options);
DifferenceBodies(first, second, options);
```

`BodyBooleanOptions3d::tolerance` 是全流程唯一调用方几何容差来源。距离容差用于点焊接、平面距离、短边和几何等价判定；角度容差用于平面法向平行判定。不得在中途退回全局默认 epsilon，也不得把角度容差当作距离容差。新增的 `BodyBooleanCapabilities3d::generalIntersection` 改变导出结构 ABI；当前项目版本为 `1.0.0`，实施版本升级为 `2.0.0`，共享库 `SOVERSION` 随项目主版本升至 `2`。发布说明明确要求所有下游重新编译，不承诺旧二进制兼容。

`operateOnShells` 仍返回 `UnsupportedOperation`，本次不扩展多 shell 输入。现有 `preserveInputOrientation` 当前未参与实现，不能描述为已有行为；本次保留该字段但添加编译期弃用标记，并规定所有成功结果始终采用实体外边界/内腔边界各自正确、规范化的面方向和环起点，输入整体翻转不改变结果实体集合或规范输出。调用方不应再依赖该字段改变结果方向。该弃用及迁移说明写入使用说明。

本次不新增工作预算字段或预算耗尽状态，避免未经性能基准校准的固定阈值拒绝本可正确完成的运算。实现仍须采用确定性处理顺序，并在数值或拓扑结果无法证明正确时明确失败，不得返回未经验证的近似结果。

### 3.2 结果状态

沿用 `BodyBooleanResult3d` 的 payload 布局，并在 `BodyBooleanIssue3d` 末尾追加 `NumericalUncertainty`，保持现有枚举值不变。调用方按 `issue` 分支处理，不解析 `message`。状态契约如下：

- 成功单连通实体结果：`issue == None`，`body` 表示一个有效连通实体（可含多个嵌套边界 shell），`bodies` 为空，`producedEmptyResult == false`。
- 成功多连通实体结果：`issue == None`，`body` 为空，`bodies` 含至少两个有效且彼此不连通的实体；每个实体内部可含多个嵌套边界 shell，`producedEmptyResult == false`。
- 成功空结果（交集或差集）：`issue == None`，`body` 为空，`bodies` 为空，`producedEmptyResult == true`。
- 输入非法：`InvalidInput`，所有 payload 清空且 `producedEmptyResult == false`。
- 合法输入在当前容差下无法证明数值或拓扑正确：`NumericalUncertainty`，所有 payload 清空。
- 合法但超出输入能力合同（曲线边、非平面支撑面、多 shell）：`UnsupportedOperation`，所有 payload 清空。

`NumericalUncertainty` 是新的结构化状态；应用方不得把它折叠成空结果。

失败构造统一经过一个清理函数，确保 `issue != None` 时没有可消费 payload。成功返回前除调用 `IsSuccess()` 外，必须验证 `body`、`bodies`、`producedEmptyResult` 三种 payload 形态互斥，验证 `bodies` 中各实体非空且互不连通，并验证每个实体内部 shell 的嵌套关系；`IsSuccess()` 本身不负责这些检查。

### 3.3 能力声明

为消除“general”字段是否包含交集的歧义，在 `BodyBooleanCapabilities3d` 中追加 `generalIntersection`，并定义以下字段语义：

| 能力字段 | G-16 完成后的值 | 含义 |
| --- | --- | --- |
| `generalUnion` | `true` | 合同内平面单 shell 多面体通用并集 |
| `generalIntersection` | `true` | 同一输入合同下的通用交集，含多分量/空结果 |
| `generalDifference` | `true` | 同一输入合同下的通用差集，含多分量/空结果 |
| `generalBrepCsg` | `false` | 不支持任意曲线/曲面 BRep CSG；三项平面多面体能力由各自字段声明 |
| `nonConvexBodies` | `true` | 上述三项均支持非凸输入 |
| `multiShellBodies` | `false` | 多 shell 输入仍不支持；输出单个连通实体可包含多个嵌套边界 shell，多连通实体以 `bodies` 表达 |
| `curvedBoundaries` / `nonPlanarSupportSurfaces` | `false` | 曲线边及非平面支撑面仍不支持 |

新增能力字段追加到结构末尾。能力声明只在三种操作及本方案所有关系验收均通过后更新；否则保持对应字段为 `false`。既有 `nonCoplanarConvexPolyhedralIntersection` 等子集字段继续准确反映快捷路径。

### 3.4 调用方使用方式

实现交付时，`docs/使用/使用说明.md` 同步加入以下使用契约：

```cpp
Geometry::BodyBooleanOptions3d options{};

const auto result = Geometry::DifferenceBodies(first, second, options);
switch (result.issue)
{
case Geometry::BodyBooleanIssue3d::None:
    if (result.producedEmptyResult)
    {
        // 运算已证明为空。
    }
    else if (!result.bodies.empty())
    {
        // 读取每个闭合连通分量。
    }
    else
    {
        // 读取 result.body。
    }
    break;
case Geometry::BodyBooleanIssue3d::InvalidInput:
case Geometry::BodyBooleanIssue3d::UnsupportedOperation:
case Geometry::BodyBooleanIssue3d::NumericalUncertainty:
    // 不读取 body/bodies；按 issue 修正几何或能力范围。
    break;
}
```

调用方先用 `GetBodyBooleanCapabilities3d()` 检查相应操作字段；`generalUnion`、`generalIntersection` 和 `generalDifference` 分别声明本方案定义的平面单 shell 输入合同；`generalBrepCsg` 仍为 `false`，表示不支持任意曲线/曲面 BRep 的通用 CSG。成功时根据 `producedEmptyResult`、`body` 和 `bodies` 三者互斥读取结果；`body` 或 `bodies[i]` 可含多个按嵌套方向定向的 shell。任一失败状态下都不得读取实体 payload。`preserveInputOrientation` 弃用后不再控制输出方向。

## 4. 算法总览

采用平面面片分割与边界片段重建的确定性 CSG 流程，不以体素化或三角网格近似替代精确平面边界运算。几何只使用直线边和平面面片；输出保留多边形面，不要求三角化。

内部表示统一为“定向凸面片”：先将每个平面面环（含孔）用现有平面三角化能力确定性剖分为非退化三角片；无法在调用容差下证明三角剖分完整时返回 `NumericalUncertainty`。三角片只作为内部工作片，输出允许保留三角片边界。对输入 A、B 执行：

1. **两阶段校验。** 先完整验证结构拓扑和几何有效性，失败返回 `InvalidInput`；再检查输入能力（曲线边、非平面面、多 shell），合法但超范围返回 `UnsupportedOperation`。
2. 将两输入规范化为内部定向凸面片集：统一外法向、确定性三角化、局部二维坐标、来源和原面/环身份。保留来源用于诊断及排序，不暴露内部 ID。
3. 使用包围盒和面包围盒做保守剪枝。只将包围盒分离用于快速路径，不从包围盒重叠推断实体相交。
4. 对非平行支撑平面求交线并裁剪到三角片；对平行且共面的三角片构造二维边界 arrangement。将每个片分割成内部凸片，事件端点需同时通过两侧平面残差和参数范围回代验证。
5. 每个分割凸片用其严格内部的面积加权质心作见证点；验证质心到片边界的距离大于距离容差，并验证其到待分类实体非共面边界的最小距离大于距离容差。共面边界由 arrangement 归属，不进入射线分类。若没有可证明的内部见证点，返回 `NumericalUncertainty`。
6. 对见证点采用至少三条固定、互不平行的规范射线进行闭壳奇偶分类。三角化产生的同一原始面内部共享边/顶点不是实体边界事件：相同支撑面上的命中须按原始面身份及交点归并并只计一次；只有命中真实 shell 边/顶点或落入容差带时才作废该方向。至少两条有效方向必须给出一致分类，否则返回 `NumericalUncertainty`。
7. 按并、交、差片段表选择和翻转片段，合并唯一共面重合片；构造有向邻接图并缝合面环。
8. 按共享拓扑事件重建边界 shell，再按三维实体连通性和 shell 包含层级分组为输出实体；同一实体的外壳与内腔壳放在同一个 `SCBrepBody`。只合并拥有同一事件身份的顶点/边，不以坐标距离单独决定拓扑身份。
9. 按 shell 包含深度定向边界：外层材料边界指向实体外部，内腔边界指向空腔，嵌套层级交替；每个输出实体的带符号 shell 体积和必须为有限正值。验证每个 shell 的闭合/流形、实体的边界方向、支撑平面及有效体积，并通过独立运算分类回查验证边界覆盖。失败一律不返回部分 payload。
10. 按规范排序分量、面、环、边和顶点，封装为 `SCBrepBody`；Polyhedron 入口通过现有转换进入相同内核。

## 5. 面分割与边界关系处理

### 5.1 非共面相交

对非平行支撑平面，计算两平面的交线，再将交线裁剪到各自的面区域。交线段端点来自边-平面交点或已有顶点，计算后须投影/回代核验两面支撑残差和参数范围。片段切分后的交点按容差聚类，但聚类必须受局部尺度与拓扑邻接约束，不能仅凭空间距离合并相近但不相连的薄壁顶点。

相邻多面交线共享端点时，必须由规范事件键和稳定排序复用顶点。事件落在边/顶点处应归并为同一个拓扑事件，不能生成零长边或重复面片。无法确认事件归属时报告数值不确定失败。

### 5.2 共面面片

共面支撑面是 G-16 必须覆盖的正式关系，不得将其一概标为 Unsupported。将两面边界映射到同一个确定性局部二维坐标系，构造包含外环和孔环的平面边界 arrangement，切分重叠区、差异区及边界重合段，再把二维片段提升回原支撑平面。

共面处理需明确区分：正面积重叠、部分重叠、边界完全重合、相接但无面积重叠及环方向相反。重合片段只保留一次，并依 CSG 结果的外法向决定方向。二维 arrangement 若出现无法唯一解释的重叠、悬空边、非流形分叉或容差下次序不确定，整个操作失败。

### 5.3 边/点接触与重合边界

G-16 采用正则化实体语义（结果只保留三维正体积区域的边界）；低维接触本身不作为零厚度面/边写入输出。结果契约如下：

| 输入关系 | 并集 | 交集 | 差集 A-B |
| --- | --- | --- | --- |
| 正体积相交 | 一个连通实体 | 一个或多个连通实体 | 一个或多个连通实体，也可能为空 |
| 纯面接触 | 一个合并实体 | 空结果 | A 原实体 |
| 仅棱/点接触 | 两个实体，分别列于 `bodies` | 空结果 | A 原实体 |
| 相离 | 两个实体，分别列于 `bodies` | 空结果 | A 原实体 |
| 相同几何边界 | 一个规范化实体 | 一个规范化实体 | 空结果 |

若纯面接触并集的共享面抵消后仍无法形成有效闭合流形，或任一结果边界无法按壳嵌套关系分组，返回 `NumericalUncertainty`，不得返回部分实体。棱/点接触的并集按两个各自有效的实体分量表达，不将接触位置焊成非流形拓扑。相切差集不生成零厚度实体。

相同边界、同向/反向重合面、相邻共面面片需在拓扑事件身份层去重。容差焊接不能把本来分离的实体焊成接触，也不能把薄但有效的几何压扁；受尺度影响无法安全判定时返回 `NumericalUncertainty`。

## 6. 片段选择规则

以下规则以 A 为左操作数、B 为右操作数，片段的法向沿输入实体外向：

| 运算 | A 的片段 | B 的片段 |
| --- | --- | --- |
| Union | 位于 B 外部的片段保留 | 位于 A 外部的片段保留 |
| Intersection | 位于 B 内部的片段保留 | 位于 A 内部的片段保留 |
| Difference | 位于 B 外部的片段保留 | 位于 A 内部的片段保留并反转方向 |

边界分类结果必须显式区分 inside、outside、boundary 和 unknown。落在边界上的片段通过局部邻域/法向两侧分类确定应保留的唯一边界；不能凭任意扰动方向选择。适用于同一平面重合片段的归属由共面 arrangement 分支统一确定。

若边界分类无法证明，或两侧规则导致同一几何片段被重复保留/同时反向，返回 `NumericalUncertainty`。不得以随机采样或依赖输入遍历顺序的首次命中消解冲突。

## 7. 拓扑重建与确定性

### 7.1 重建

重建以有向分割边为输入。每条有效闭合 shell 边必须恰好被两个相反方向的面环使用。对每个面片，在其支撑平面内以端点和邻接关系形成闭环；区分一个外环和零个或多个孔环。所有面环至少包含三个有效顶点，边长大于距离容差，面面积须可证明为正且有限；完成壳嵌套分组后，每个实体的带符号 shell 体积和须为正且有限，单个内腔 shell 的带符号体积按其反向定向可为负。

完成面环后，按共享拓扑边划分闭合边界 shell；再用确定性点包含和嵌套层级，把一个连通材料实体的外壳及内腔壳归入同一 `SCBrepBody`，把互不连通的材料实体分别放入 `body` 或 `bodies`。每条 shell 边恰被两个方向相反的 coedge 使用；顶点扇闭合。外壳与内腔壳按包含深度交替定向，实体有向体积为各 shell 带符号体积之和且必须有限为正。几何坐标相近但拓扑上分离的片段不得自动共用 edge。非流形边/顶点扇、重复面、开边、嵌套关系不确定或无法区分的薄片均使整个结果返回 `NumericalUncertainty`。

### 7.2 稳定顺序

为输入面和候选事件建立与输入遍历顺序无关的规范排序键：规范化支撑平面（法向符号与平面常数一致处理）、量化仅用于排序而非合并的坐标键、几何边界循环的最小循环表示，以及 A/B 来源和局部几何参数。环方向在排序前按语义规范化；输出方向在排序后恢复为外向。

顶点、边、面和 shell 依赖排序键稳定编号。不能使用 unordered 容器迭代顺序产生最终输出顺序。若两个不同拓扑对象在容差和排序精度下键完全相同且无法证明等价，则失败，不采用未定义的任意先后顺序。

## 8. 输入校验、容差和失败处理

输入校验分成两个严格有序阶段。第一阶段检查 `options.tolerance.IsValid()`、几何有限性及每个 shell 的结构有效性，覆盖：shell 闭合、每边两个相反 coedge、loop 首尾闭合、端点与曲线端点一致、环自交/退化、面环位于支撑面、方向一致和非零有向体积；任一结构问题返回 `InvalidInput`。第二阶段只对结构已证明有效的输入判断能力：曲线边、非平面支撑面或多个 shell 返回 `UnsupportedOperation`。因此，shell 数量限制不作为结构非法处理；非法结构即使同时具有不支持特征，也必须先返回 `InvalidInput`，保持现有状态优先级。

现有 `SCBrepBody::IsValid()` 不能单独证明 shell 闭合流形，因此继续使用并加强布尔专用校验。`IsClosedManifoldSingleShell` 等辅助函数须接收完整 `SCGeometryTolerance3d`，不能再以 `distanceEpsilon` 同时填充角度容差。

调用容差贯穿平面分组、交点计算、二维 arrangement、交线端点合并、点焊接、面分类、拓扑重建和结果校验。距离、角度容差分别使用 `distanceEpsilon`、`angleEpsilon`；不允许调用辅助函数时用距离容差覆盖完整 tolerance。所有除法、叉积、面积、体积、参数求解均进行有限性及退化检查。

每个阶段返回内部明确状态（invalid、unsupported、numerically uncertain、success），顶层映射至 `BodyBooleanIssue3d` 的对应枚举。失败不得残留 `body`、`bodies` 或空结果标志。`message` 只用于诊断；调用方通过 `issue` 分辨 `InvalidInput`、`UnsupportedOperation` 和 `NumericalUncertainty`。

## 9. 体积与结果验证

所有可验证结果执行以下检查：

1. 每个输出连通实体的全部边界 shell 通过闭合、流形、面平面性、环拓扑和有限坐标校验；内腔 shell 按嵌套深度正确分组及定向。
2. 每条 shell 拓扑边恰有两个方向相反的 coedge 使用；每个顶点的局部面扇闭合且无分离扇被错误焊接。
3. 每个实体的带符号 shell 体积和有限且严格大于尺度相关的退化阈值；空结果只允许在对应集合运算几何确实为空时产生。
4. 计算输入体积 `VA`、`VB`、可证明时的交集输出总量 `VI` 与各运算输出总量 `VR`，在明确的累计误差界内验证：并集 `VR = VA + VB - VI`；差集 `VR = VA - VI`。交集运算和差集验证必须独立生成并验证 `VI`；并集若无法构造可验证的正体积交集，则按 `VI=0` 验证 `VR = VA + VB`，只有候选并集体积与输入体积和在调用容差内一致时才可通过。该规则允许正则化并集处理纯面接触、棱/点接触和相离输入，不得把交集构造不可用本身作为并集失败；超过容差的体积差仍返回 `NumericalUncertainty`。运行时体积关系是交叉一致性检查，不能替代边界闭合、分类和片段覆盖证明；能力测试还须使用具有解析体积的独立 fixtures 验证。相离、包含及等价快捷路径也执行适用的不变量检查。
5. 输出边界片段覆盖所需外边界，内部片段成对抵消；无未使用边、无重复边界片段、无遗漏的已分类外边界片段。
6. 对空交集和空差集分别确认两实体没有正体积交集、以及 B 完全覆盖 A（含容差和边界关系）；不能把“没有成功构造片段”视为空集。

体积关系是必要条件，不可单独证明结果拓扑正确；必须与边界闭合、分类和片段覆盖检查共同通过。

## 10. 快捷路径与一般路径的关系

保留现有等价体、包围盒分离、轴对齐盒以及非共面凸体交集快捷路径，以控制常见场景成本。并、交、差一般路径先处理各自可证明的等价、相离、包含及已识别盒体关系，再进入通用面片内核。

所有快捷路径输出必须满足同一结果验证和确定性约束。快捷路径失败后只允许在输入合同完整且通用路径可继续证明结果正确时进入；不能把快捷路径的数值失败降级成未经验证的近似结果。

`PolyhedronBody` 与 `SCBrepBody` 必须进入同一个并、交、差语义内核。Polyhedron 转 BRep 失败按无效输入处理；转出结果再次执行统一预检。不得为两个入口维护行为不同的算法。

## 11. 文件修改计划

### 11.1 必改文件

| 文件 | 修改内容 |
| --- | --- |
| `Source/Core/BodyBoolean.cpp` | 拆分现有关系快捷路径与一般平面 CSG 内核；实现面片相交/共面 arrangement、片段分类、选择、缝合、连通分量输出、确定性排序和完整后验验证；统一失败清理。 |
| `Include/Core/BodyBoolean.h` | 在 `BodyBooleanIssue3d` 末尾追加 `NumericalUncertainty`，在 `BodyBooleanCapabilities3d` 末尾追加 `generalIntersection`。保留三个入口签名及已有枚举值，标注 `preserveInputOrientation` 弃用并明确新增字段和状态。 |
| `CMakeLists.txt` | 将项目版本从 `1.0.0` 升至 `2.0.0`，使共享库 `SOVERSION` 升至 `2`；变更原因是 `BodyBooleanCapabilities3d` 追加 `generalIntersection`。发布说明要求下游重新编译并说明旧二进制不兼容。 |
| `docs/审查整改/H5布尔运算能力边界.md` | 更新能力声明、支持输入关系、共面/接触/非凸并交差语义和失败规则。 |
| `docs/质量/几何能力矩阵.md` | 将一般平面闭合多面体并、交、差能力状态更新为已实现，列出仍不支持的曲线/曲面及多 shell 输入边界。 |
| `docs/使用/使用说明.md` | 说明 `NumericalUncertainty`、`generalIntersection` 和弃用的 `preserveInputOrientation`；提供三操作调用、按 `issue` 分支及多体/空结果读取示例。 |
| `UnitTests/Capabilities/Geometry3d/TestBodyBoolean3d.cpp` | 增加公共结果契约、能力声明、共面/接触/包含和交换规律验收。 |
| `UnitTests/Capabilities/Geometry3d/TestBodyBooleanRotated3d.cpp` | 增加任意朝向凸体与局部斜切实体的并、交、差回归。 |
| `UnitTests/Capabilities/Geometry3d/TestBodyBooleanPolyhedron3d.cpp` | 增加 Polyhedron 非凸输入、多个输出分量、含内腔输出、空结果和方向/顺序稳定性验证。 |
| `UnitTests/Capabilities/Geometry3d/TestBodyBooleanBrep3d.cpp` | 增加 BRep 三操作同语义验证、共面片段和多分量返回验证。 |
| `UnitTests/Gaps/Geometry3d/TestBodyBoolean3dGaps.cpp` | 将已覆盖用例迁入能力测试或更新为只保留超出 G-16 合同的缺口，避免旧测试继续断言一般并交差不支持。 |
| `UnitTests/CMakeLists.txt` | 仅当新增测试源文件或目标时登记；优先扩展现有测试文件，避免无必要修改。 |

若需要新增内部算法文件，先检查现有 CMake 按源文件登记方式，并只登记实际新增的内部头/源；不得把布尔细节放入公共头文件。测试文件清单可根据最终实现拆分收敛，以上清单不要求机械地修改每个文件。

### 11.2 不修改范围

- 不修改 `SCBrepBody`、`PolyhedronBody` 的公共数据布局来承载临时布尔状态。
- 不增加外部几何/CSG 依赖，不引入网格近似路径。
- 不扩展曲线边、非平面面和多 shell 输入。
- 不修改 Quantity 仓库；Quantity 筏板边坡回归由业务侧方案负责。
- 保留 `IntersectBodies` 公开函数签名；其支持范围按本方案扩展到通用平面多面体。

## 12. 验收用例

### 12.1 正常几何关系

- 任意朝向凸体的正体积相交、并集与差集，覆盖不同面法向，不局限于 Z 轴旋转盒。
- 非凸体并、交、差，包含凹槽、斜切面和交线穿过多个面片的场景。
- 相离体：并集返回两个有效单 shell 体，差集返回左体。
- A 包含 B、B 包含 A、等价输入：验证并集/交集/差集实体集合、含内腔差集及空结果语义。
- 差集产生两个及以上互不相连闭合实体；验证 `bodies` 数量、每个 body 的嵌套 shell 分组正确且总边界完整。
- B 覆盖 A 时差集返回 `producedEmptyResult`，无 payload 实体。

### 12.2 退化接触与共面

- 正体积交叠、纯面接触、仅棱接触、仅点接触、相离和完全重合分别按第 5.3 节结果表验证三种操作的精确 payload 形态；交集的多个不连通结果验证为多个实体分量。
- 共面支撑面部分重叠、完全重合、方向相反、共享边、共面区域内含孔。
- 两体只有共面边界而内部相离或包含边界接触。
- 相邻原始边形成的附加体互相重叠、切除体彼此相邻、附加体与切除体交叠；采用筏板边坡几何形状构造通用 Geometry fixtures。
- 凹形基体与局部斜切附加/切除体，覆盖多次并、交、差运算顺序和每步结果验证。

### 12.3 稳定性、方向和数值

- 交换并集输入，结果在规范拓扑和几何上相同；差集验证左右顺序语义不同且稳定。
- 反转输入面环及整体面方向、轮换环起点、重排面输入，规范输出的实体集合和拓扑顺序稳定。
- A 完全包含 B 的差集必须返回一个带外壳和内腔壳的 `SCBrepBody`，其带符号总体积为 `VA - VB`；多处内腔及多连通差集分别验证 shell 分组和 `bodies` 组织。
- 同一几何按多个尺度平移/缩放后，在按比例选择容差时保持等价结果。
- 薄壁接近容差、短边、近共面非共面、交点靠近顶点、近切触等数值边界，确认无法证明时失败而非误报空集。
- 非有限数、坏索引、开壳、边使用次数错误、方向不一致、非平面环、曲线边、多 shell 输入按状态分别拒绝；非法拓扑且同时含曲线边时验证 `InvalidInput` 优先于 `UnsupportedOperation`。
- 所有成功输出验证闭合、流形、方向一致及体积关系；失败结果统一断言无 payload。

## 13. 实施阶段与交付顺序

1. **公开合同与输入预检**：追加数值不确定状态和能力字段；明确 InvalidInput 优先于 UnsupportedOperation；同步弃用字段语义。
2. **规范工作表示**：面环含孔确定性三角化、方向规范化和来源保留；固定规范排序键。
3. **几何事件层**：实现非共面裁剪、共面 arrangement、交点回代和稳定拓扑事件键。
4. **分类和三操作片段层**：实现严格内部见证点与多射线奇偶分类；按并、交、差表分别选择片段。
5. **拓扑输出层**：构造有向邻接、闭合面环和多分量输出，执行方向规范化及确定性排序。
6. **结果证明与接入**：做闭合/流形、边界覆盖、体积关系和解析 fixtures 验证；让 Polyhedron 与 BRep 共享内核并保留快捷路径。
7. **能力与使用文档同步**：完整验收通过后更新接口头、H5 边界、能力矩阵及使用说明。
8. **测试移交**：补齐规定测试代码与 Quantity 回归契约；按仓库离线约束不由本工作模式中的 AI 执行构建或测试。

每阶段应独立保持失败安全：未完成阶段不允许通过能力字段宣告支持。若通用算法无法在现有类型和误差模型下满足上述证明条件，保留对应能力字段为 `false`，并按新增状态返回失败；不得仅为满足阶段进度而将不确定输出视作成功。

## 14. 完成标准

1. 三种公开操作均能对符合输入合同的非凸、任意朝向平面多面体完成布尔运算，覆盖共面与低维接触，结果遵守第 5.3 节正则化语义。
2. 多个不相连输出体、交集/差集空结果及并集结果使用既有 payload 结构准确表达。
3. 每个成功输出实体均有效、闭合、流形；外壳与内腔壳按嵌套深度正确交替定向，实体带符号总体积为正。数值无法证明时返回 `NumericalUncertainty` 且不带可消费 payload。
4. 调用容差贯穿全部阶段，运算按确定性规则处理。
5. 相同规范输入和选项产生确定性拓扑、分量及顺序。
6. 体积守恒、闭合/流形和边界片段覆盖检查共同通过，并由解析体积 fixtures 独立验收。
7. Polyhedron 与 BRep 入口在等价输入上得到一致的三操作语义。
8. `generalIntersection`、`generalUnion`、`generalDifference`、`generalBrepCsg` 和 `nonConvexBodies` 的含义与验收结果一致；非平面面、曲线边和多 shell 输入仍明确标为不支持。
9. 使用说明展示新增失败状态和弃用字段的调用方式；发布说明标注 ABI 主版本变化并要求下游重新编译。G-16 所列 Geometry 用例和 Quantity 筏板回归契约可供后续执行方验证；Quantity 业务输入组装、Shape 持久化协议及产品接入不属于本方案。