# SCGeometry 能力差距补全实施文档

## 1. 文档目的

本文依据 `D:\code\StableCore\Quantity\Docs\Design\Geometry\SCGeometry能力差距需求.md` 编写，用于指导 SCGeometry 补齐 CAD 导入和动态观三维捕捉所需的 G-01～G-09 能力。

本文是实施方案，不是完成验收记录。实现阶段必须同时提交公开头文件、实现、能力声明和能力测试；Quantity 只接入正式接口，不在自身模块复制几何算法。

目标版本按能力依赖拆分为四个里程碑。G-07 前移至 M1，作为周期校验、包围盒及 M2 裁剪和视图的前置能力；G-03、G-06 分别按已有曲线和新增仿射圆锥曲线拆分交付子集：

| 里程碑 | 能力 | 交付目标 |
|---|---|---|
| M1 | G-01、G-03a、G-06a、G-07 | bulge 精确成弧；线、圆弧、NURBS 参数区间包围盒；已有类型 CAD 校验及 NURBS 周期参数契约 |
| M2 | G-02、G-03b、G-06b、G-05、G-08 | 三维仿射圆锥曲线及其校验、包围盒；三维深度区间裁剪；保参数域变换曲线视图 |
| M3 | G-04 | 基于已发布周期参数契约的误差受控采样 |
| M4 | 跨能力验收与 Quantity 迁移 | 完成 G-05/G-08 结果接入、跨能力验收和缺口标记迁移 |

能力声明必须按上述子集发布。M1 的 G-06a 包含第 9 节的已有二维/三维类型及 NURBS 周期校验，M2 的 G-06b 增加 `SCAffineConic3d` 校验；`cadValidation` 只声明当前版本已发布重载的支持范围。M1 不能把尚未包含仿射圆锥曲线的 G-03a 声明为完整 G-03，也不发布依赖该类型的校验和包装工厂重载。

## 2. 当前基线与实施原则

当前公共能力主要分布在以下接口：

- `Include/Geometry2d/SCArcSegment2d.h`：已有中心、半径、起始角和扫掠角，但没有 bulge 契约。
- `Include/Geometry3d/ISCCurve3d.h`：已有参数域、求值、整曲线包围盒和克隆接口。
- `Include/Geometry3d/SCLineCurve3d.h`、`Include/Geometry3d/SCNurbsCurve3d.h`：已有线曲线和 NURBS 曲线实现。
- `Include/Core/Measure.h`：已有整曲线 `Bounds()`，没有参数区间、误差证明和失败状态。
- `Include/Core/Sampling.h`：只有二维线段、圆弧和固定分段采样。
- `Include/Core/Validation.h`：已有多边形、网格、Polyhedron、BRep 和 Section 校验，没有 CAD 几何统一校验。
- `Include/Core/GeometryEvidence.h`：已有 `SCGeometryOperationState`、`SCGeometryFailureReason` 和 `SCGeometryEvidenceStatus`，新操作结果沿用其状态契约。

实施遵循以下规则：

1. 保持现有模块分层。跨对象的 CAD 几何服务放入 `Core`，参数曲线类型放入 `Geometry2d` 或 `Geometry3d`，数值细节放入 `Source/Detail`。
2. 旧接口继续保留。新增状态入口和显式参数域入口不通过删除旧重载实现迁移。若某项能力必须改变已有公共行为，必须在本实施文档、对应接口说明和 Quantity 迁移说明中明确版本边界。
3. 所有输入、容差、参数和中间结果先检查有限性。负容差、NaN、无穷大和不可表示结果不能降级成普通成功。
4. 新增算法操作结果显式按 `state`、`payloadValid`、`payload`、`evidence` 排列。CAD 校验结果的 `payload` 内另含对象是否有效；参数规范化结果同样使用状态包装器。
5. 参数域是数据的一部分。裁剪、变换、采样、包围盒和投影不得把原参数隐式重映射到 `[0,1]`。只有输入类型本身明确采用 `[0,1]` 时，才能使用该域。
6. 精确结果、保守结果、已证明近似结果、未证明近似结果和未知结果必须分开表达。固定采样只能生成带误差声明的近似结果，不能冒充精确或已证明结果。
7. 新结果的排序、去重和第一个错误规则必须确定。同一输入、容差和算法版本必须产生相同的参数顺序、事件来源和诊断位置。

## 3. 统一状态、容差和证据契约

### 3.1 状态解释

| 状态 | 使用条件 | payload 规则 |
|---|---|---|
| `InvalidInput` | 输入对象、参数域、容差或变换不满足调用契约 | `payloadValid=false` |
| `HasResult` | 操作完成，payload 满足该接口的精度或覆盖声明 | `payloadValid=true` |
| `NoResult` | 已有完备证据证明不存在结果 | `payloadValid=false` 或携带明确空 payload，不能用于“搜索未找到” |
| `NonUnique` | 存在连续重合、多个不可合并结果或其它非唯一事实 | 是否可读由具体 payload 定义，必须在接口说明中固定 |
| `Unknown` | 找到部分结果但不能证明完整性、误差或否定结论 | 可以 `payloadValid=true`，但调用方必须检查质量字段和 evidence |

`SCGeometryEvidenceStatus.reasons` 使用位掩码。成功且没有附加原因时必须显式写入 `None`，不能依赖当前结构体默认值；未知、未证明近似和预算耗尽必须携带对应原因。`payloadValid=true` 只表示 payload 的字段可读取，不表示结果已经完整、唯一或最优。

共享的 `SCCadGeometryTolerance`、`SCGeometryResultQuality`、`SCCadGeometryCapabilities` 以及不按值持有曲线类的 CAD payload/result 统一声明在 `Include/Core/CadGeometryTypes.h`，包括 3D bulge、包围盒、采样、裁剪、校验、NURBS 参数规范化和状态求值结果。该头直接包含所需的点、向量、区间、三维圆弧数据、求值结构、证据和标准容器头，不包含任何曲线类头；`ISCCurve3d` 仅作前置声明供 `std::shared_ptr<const ISCCurve3d>` 使用。`SCArcSegment2d` 是曲线类，按值持有它的 `SCBulgeArcPayload2d` 及对应 `SCBulgeArcResult2d` 放在 `CadGeometry.h`，由该头直接包含 `Geometry2d/SCArcSegment2d.h` 提供完整定义。按值包含 `SCAffineConic3d` 的 `SCAffineConicTransformResult3d` 在 `SCAffineConic3d.h` 的类完整定义之后声明。`CadGeometry.h` 直接包含所用的正式曲线头，声明上述 2D bulge 类型、CAD 算法入口和 `GetCadGeometryCapabilities()`；`Measure.h`、`Sampling.h`、`Validation.h` 和各曲线头直接包含 `Core/CadGeometryTypes.h`，不得反向包含 `CadGeometry.h`。算法头对仅以引用传入的曲线使用前置声明，完整定义由实现文件直接包含。公共 `std::vector`、`std::optional` 和 `std::shared_ptr` 沿用仓库既有的标准库 ABI 约定，不宣称跨不同编译器或标准库 ABI 兼容。

新增统一质量枚举：

```text
enum class SCGeometryResultQuality {
    Exact,
    Conservative,
    VerifiedApproximation,
    UnverifiedApproximation
};
```

`Exact` 表示按对象定义直接求得；`Conservative` 表示已证明覆盖真实曲线；`VerifiedApproximation` 表示误差上界已证明；`UnverifiedApproximation` 表示已有有限 payload 但误差或覆盖尚未证明。包围盒、采样和裁剪结果不得各自定义含义冲突的质量枚举。

G-04 达到样本上限或细分深度上限但无法证明误差时使用 `state=Unknown`、`quality=UnverifiedApproximation`、`errorProven=false`；不能使用 `HasResult` 表示误差已满足。

### 3.2 新增失败原因

在 `Include/Core/GeometryEvidence.h` 追加枚举位，不改变既有枚举值。现有 `Unrepresentable` 为 `1u << 11`，新增值固定如下：

```text
InvalidNormal             = 1u << 12
InvalidBasis              = 1u << 13
SingularTransform         = 1u << 14
IllConditionedTransform   = 1u << 15
InvalidParameterRange     = 1u << 16
InvalidKnot               = 1u << 17
InvalidWeight             = 1u << 18
SampleBudgetExceeded      = 1u << 19
SubdivisionDepthExceeded  = 1u << 20
UnsupportedCurve          = 1u << 21
InvalidRegion             = 1u << 22
PeriodicContractInvalid   = 1u << 23
```

`InvalidNormal` 表示法向量为空、非有限或不满足单位向量要求；`InvalidBasis` 表示基向量长度、线性无关性或参数化不满足要求；`SingularTransform` 和 `IllConditionedTransform` 只用于要求可逆的变换；其余值按名称表达对应机器可判定事实。

失败原因只表达机器可判定事实。中文诊断由 Quantity 根据原因、对象索引和位置字段生成，Geometry 不生成面向产品的中文字符串。

### 3.3 CAD 校验容差

新增 `SCCadGeometryTolerance`。字段、单位和默认策略固定如下：

```text
struct SCCadGeometryTolerance {
    SCGeometryTolerance3d geometry{};
    double unitLengthEpsilon{kDefaultEpsilon};
    double relativeSingularValueEpsilon{1e-12};
    std::size_t maxSubdivisionDepth{32};
    std::size_t maxRootIsolationIterations{4096};
    std::size_t maxRootIsolationNodes{4096};
};
```

`geometry.distanceEpsilon` 使用长度单位，`geometry.angleEpsilon` 使用弧度，`geometry.parameterEpsilon` 使用对象参数单位，`geometry.boxPadding` 使用长度单位；`unitLengthEpsilon` 是无量纲长度偏差，`relativeSingularValueEpsilon` 是无量纲相对阈值，三个预算字段是正整数。所有浮点字段必须有限且非负，其中 `unitLengthEpsilon` 必须满足 `0 <= unitLengthEpsilon < 1`，相对奇异值阈值必须为有限正数，三个预算必须大于零。容差不满足上述条件时，操作返回 `InvalidInput`、`payloadValid=false`，调用方不得读取校验结果 payload。`maxRootIsolationIterations` 和 `maxRootIsolationNodes` 专供 G-05 的根隔离使用，不能由实现隐式取消或扩大。

单位向量检查先要求各分量有限，再以稳定范数确认 `length` 有限且严格大于零，最后检查 `abs(length - 1) <= unitLengthEpsilon`。容差先于向量判定校验；容差有效但向量为零、范数非有限或长度偏差超限时返回 `InvalidInput + InvalidNormal`，不得归一化零向量。通过检查后，允许归一化的接口可使用内部副本；G-05 按第 8.1 节保留输入方向，不隐式改变深度函数。参数区间默认要求有限且 `min <= max`，零长度区间表示单点区间并由各操作定义其结果。

新增结果结构不引入统一的公共结果模板，避免把不同 payload 的约束隐藏在模板参数中。每个公开结果按以下顺序显式声明：

```text
SCGeometryOperationState state;
bool payloadValid;
Payload payload;
SCGeometryEvidenceStatus evidence;
```

G-06 的校验结果也遵循此顺序；`payload.valid` 表示对象校验结论，`state=HasResult` 表示校验操作本身完成，`state=InvalidInput` 表示校验参数或对象句柄无法读取，或校验容差不合法。

## 4. G-01：bulge 精确转弧

### 4.1 公共接口

以下 3D payload/result 声明在 `Include/Core/CadGeometryTypes.h`；2D payload/result 和全部函数声明在新增的 `Include/Core/CadGeometry.h`。后者直接包含共享类型头和 `Geometry2d/SCArcSegment2d.h`，保证按值成员具有完整定义：

```text
// Core/CadGeometryTypes.h
struct SCBulgeArcPayload3d {
    SCArcSegment3d arc{};       // 归一化路径参数 [0,1]
    SCVector3d axisU{};         // 弦方向单位基
    SCVector3d axisV{};         // unitNormal × axisU
    double startAngle{0.0};     // 相对于 axisU/axisV 的起始角
    SCIntervald parameterRange{0.0, 1.0};
};

struct SCBulgeArcResult3d {
    SCGeometryOperationState state{SCGeometryOperationState::InvalidInput};
    bool payloadValid{false};
    SCBulgeArcPayload3d payload{};
    SCGeometryEvidenceStatus evidence{};
};

// Core/CadGeometry.h，直接包含 Geometry2d/SCArcSegment2d.h
struct SCBulgeArcPayload2d {
    SCArcSegment2d arc{};
};

struct SCBulgeArcResult2d {
    SCGeometryOperationState state{SCGeometryOperationState::InvalidInput};
    bool payloadValid{false};
    SCBulgeArcPayload2d payload{};
    SCGeometryEvidenceStatus evidence{};
};

[[nodiscard]] GEOMETRY_API SCBulgeArcResult3d BulgeToArc(
    const SCPoint3d& startPoint, const SCPoint3d& endPoint,
    const SCVector3d& unitNormal, double bulge,
    const SCCadGeometryTolerance& tolerance = {});

[[nodiscard]] GEOMETRY_API SCBulgeArcResult2d BulgeToArc(
    const SCPoint2d& startPoint, const SCPoint2d& endPoint,
    double bulge, double epsilon = kDefaultEpsilon);
```

3D 结果复用现有 `SCArcSegment3d` 的路径数据语义，不扩展其公开布局。`SCArcSegment3d` 的求值参数为 `[0,1]`，几何角度由 `startRadialUnit` 和 `signedSweepRad` 表示；payload 中的局部基证据必须满足 `startRadialUnit = axisU * cos(startAngle) + axisV * sin(startAngle)`、`axisV = unitNormal × axisU`，两套字段由同一结果同时给出。2D 入口固定使用正 Z 方向并返回正式 `SCArcSegment2d`。

### 4.2 几何算法

设弦向量为 `d=end-start`，弦长为 `c`，局部单位轴为 `u=d/c`，`v=unitNormal×u`。bulge 定义为 `tan(includedAngle/4)`，有符号扫掠角为：

```text
sweep = 4 * atan(bulge)
```

对于非零有限 `bulge=b`，圆心偏移使用缩放等价式：

```text
midpoint = (start + end) / 2
center = midpoint + v * (c * (1 - b*b) / (4*b))
radius = c * (1 + b*b) / (4*abs(b))
```

实现不得直接形成可能溢出的 `b*b`、`c*(1-b*b)` 或半径平方；应在分子、分母和长度上使用稳定缩放。公式的符号与 `sweep` 一致，`bulge=1` 的 `(0,0)->(10,0), normal=(0,0,1)` 必须得到圆心 `(5,0)`、半径 `5` 和正向半圆；`bulge=-1` 的扫掠符号相反。极大有限 bulge 如果导致半径、圆心或端点回代不可表示，返回 `Unknown` 并携带 `Unrepresentable`，不能返回近似圆弧。

先按第 3.3 节检查 CAD 容差，非法时返回 `InvalidInput`、`payloadValid=false`；随后按以下固定顺序检查输入：

1. 两个端点、法向量和 bulge 有限；
2. 检查法向量范数有限、严格大于零且长度偏差不超过 `unitLengthEpsilon`；向量不满足时返回 `InvalidInput + InvalidNormal`；
3. 弦方向与法向量正交，`abs(Dot(endPoint - startPoint, unitNormal)) <= geometry.distanceEpsilon`，否则返回 `InvalidInput + InvalidBasis`；不得隐式投影或修改端点；
4. 弦长大于 `geometry.distanceEpsilon`；
5. bulge 不为零；零 bulge 由调用方按直线处理，不返回退化圆弧；
6. 半径、中心、扫掠角和局部基有限；
7. 起点和终点回代误差不超过距离容差，且正式圆弧有效。

便捷 2D 入口使用相同的公式和失败优先级。所有结果的 `evidence.region` 和 `evidence.hit` 在成功时标为 `Verified`，失败时保留对应原因。

### 4.3 文件与测试

- 新增：`Include/Core/CadGeometry.h`、`Source/Core/CadGeometry.cpp`；
- 复用：`Types/Geometry3d/SCArcSegment3d.h`、`Core/ArcOps3d.h` 的圆弧数据语义；
- 新增测试：`UnitTests/Capabilities/Core/TestCadGeometryBulge.cpp`。

测试至少覆盖 `bulge=1/-1` 半圆方向、正负小弧和大弧、零弦长、零 bulge、非单位法向、弦与法向不正交及容差边界、非有限值、可表示性失败、极大有限 bulge、端点回代误差和 2D 便捷入口。测试同时断言结果字段顺序契约和失败时 `payloadValid=false`。

## 5. G-02：三维仿射圆锥曲线

### 5.1 参数曲线类型

新增 `Geometry3d/SCAffineConic3d`，以 `class GEOMETRY_API SCAffineConic3d : public ISCCurve3d` 声明，所有在实现文件中定义的公开成员均通过类级宏导出。默认构造产生无效对象；正式构造入口固定为：

```text
SCAffineConic3d() = default;
SCAffineConic3d(
    const SCPoint3d& center, const SCVector3d& axisU,
    const SCVector3d& axisV, double startAngle,
    double sweepAngle, const SCIntervald& parameterRange);
```

对象保存 `center`、`axisU`、`axisV`、`startAngle`、`sweepAngle` 和 `parameterRange`。构造入口只保存有限、参数域有效且两个轴基非零并线性无关的对象；不满足条件时生成无效对象，状态工厂负责返回结构化失败。类型只描述三维圆、椭圆及其仿射像，统一采用以下参数语义：

```text
P(t) = center
     + axisU * cos(theta(t))
     + axisV * sin(theta(t))

theta(t) = startAngle + sweepAngle
         * (t - parameterRange.min) / (parameterRange.max - parameterRange.min)
```

`axisU` 和 `axisV` 是半轴参数基，不要求变换后正交，但必须有限、非零且线性无关。`startAngle`、`sweepAngle` 和 `parameterRange` 必须有限，`parameterRange` 保持调用者提供的原始区间并满足 `min <= max`，允许 `sweepAngle` 为负值。零长度参数区间的点值和导数规则按下文固定。

以上是数学定义，不能直接以单个 `double` 形成 `startAngle + sweepAngle*u` 后再求三角函数。实现先用稳定区间比例计算 `u`，将起始相位与增量 `delta=sweepAngle*u` 分开保存和约化，再用角度加法公式求值；必要时保留增量乘积的低位。令 `c0=cos(startAngle)`、`s0=sin(startAngle)`、`A=axisU*c0+axisV*s0`、`B=-axisU*s0+axisV*c0`，在内部等价计算 `P(t)=center+A*cos(delta)+B*sin(delta)`；公开字段和原参数域保持不变。非零参数跨度下，使用同一组相位值和 `omega=sweepAngle/span` 计算一阶导数 `omega*(-A*sin(delta)+B*cos(delta))`、二阶导数 `-omega²*(A*cos(delta)+B*sin(delta))`，乘除和平方按缩放方式求值，不能因中间量溢出拒绝最终仍可表示的结果；零长度域仍按下文返回固定点和零导数。

`Source/Detail/AffineConicNumerics.h` 统一承担带误差界的相位约化、三角求值及相位区间处理；不能仅对巨大角度与普通 `double` 的 `2*pi` 取模就声称约化可靠。起始相位约化、增量计算、三角函数及基向量组合的误差须传递至求值精度和各操作的误差或覆盖证明，不能仅检查结果有限。有限有效输入若无法证明所需精度，状态求值返回 `Unknown + NoProof`、`payloadValid=false`；无状态入口返回下文规定的可检测无效结果。G-03 的极值检查、G-04 的采样和 G-05 的深度事件隔离复用该相位内核，使用相对相位区间并保留扫掠方向、圈数与原参数对应关系，不能由舍入后的巨大绝对起止角相减恢复扫掠；无法证明极值覆盖、事件完备性或误差时返回各入口规定的 `Unknown`，不得把非零扫掠误判为常量曲线。

类型至少提供：

- `PointAt(t)`；
- `TangentAt(t)`，返回按原参数 `t` 求导的一阶参数导数，不自动单位化；
- `Evaluate(t, derivativeOrder)`，支持 0～2 阶并按参数区间跨度计算导数；
- `ParameterRange()`、`Bounds()`、`IsValid()`、`Clone()`；
- `TransformAffineConicWithStatus(conic, transform)`，使用 `SCTransform3d` 和同一参数域。

状态求值入口固定为：

```text
struct SCAffineConicEvaluationResult3d {
    SCGeometryOperationState state{SCGeometryOperationState::InvalidInput};
    bool payloadValid{false};
    SCCurveEval3d payload{};
    SCGeometryEvidenceStatus evidence{};
};

[[nodiscard]] SCAffineConicEvaluationResult3d
EvaluateWithStatus(double parameter, int derivativeOrder,
                   const SCCadGeometryTolerance& tolerance = {}) const;
```

`PointAt/Evaluate/TangentAt` 对非有限或域外参数不自动夹取。零长度参数区间仅接受其唯一参数，点值固定为 `center + axisU*cos(startAngle) + axisV*sin(startAngle)`，一阶和二阶导数均为零，不执行跨度除法，也不能声明完整圆弧。`EvaluateWithStatus` 对无效对象、容差、参数或不在 0～2 范围内的 `derivativeOrder` 返回 `InvalidInput`、`payloadValid=false`；有效输入的点或所请求导数不可表示时返回 `Unknown + Unrepresentable`、`payloadValid=false`；有限结果的相位或求值精度无法证明时返回 `Unknown + NoProof`、`payloadValid=false`；成功返回 `HasResult` 和所请求阶数。无状态的 `Evaluate` 失败时统一返回 `point` 含 NaN、`derivativeOrder=0` 的 `SCCurveEval3d`，保证 `IsValid()==false`；`PointAt` 和 `TangentAt` 失败时分别返回含 NaN 的点和向量，不能返回默认原点或零切向量冒充成功。`TangentAt(t)` 返回 `SCVector3d`，与 `EvaluateWithStatus(t, 1)` 的一阶导数使用同一参数跨度和有限性规则。

圆、椭圆和仿射后的圆锥曲线统一使用该类型。非等比变换后的圆不得继续标记为 `Circle`。镜像不由调用方重写角度或扫掠符号；镜像后的参数基直接表达新的几何方向，`parameterRange` 和参数方向保持不变。

### 5.2 变换和有效性

新增变换结果：

```text
struct SCAffineConicTransformResult3d {
    SCGeometryOperationState state{SCGeometryOperationState::InvalidInput};
    bool payloadValid{false};
    SCAffineConic3d payload{};
    SCGeometryEvidenceStatus evidence{};
};

[[nodiscard]] GEOMETRY_API SCAffineConicTransformResult3d
TransformAffineConicWithStatus(
    const SCAffineConic3d& conic, const SCTransform3d& transform,
    const SCCadGeometryTolerance& tolerance = {});
```

输入必须是有效圆锥曲线、合法 CAD 容差和有限仿射变换。输入曲线字段、变换或容差包含非有限值时返回 `InvalidInput + NonFinite`、`payloadValid=false`；其余输入无效按第 3 节返回 `InvalidInput` 和对应原因。G-02 要求接受任意有限可逆仿射矩阵，包括相对病态但仍可逆的线性部分；`relativeSingularValueEpsilon` 只用于记录奇异性诊断或证据，不得把所有病态可逆矩阵拒绝为 `IllConditionedTransform`。线性部分确认奇异时返回 `InvalidInput + SingularTransform`。有限有效输入在求值或变换中出现非有限结果、输出轴基无法保持线性无关或结果不可表示时，返回 `Unknown + Unrepresentable`、`payloadValid=false`；可逆性或数值结论无法证明时按第 9.2 节返回 `Unknown + NoProof`，不能与非法输入混用。

`SCTransform3d` 的行主序、列向量和点/向量乘法约定在新头文件注释中明确。圆锥变换只执行：

```text
center' = transform.Apply(center)
axisU'  = transform.Apply(axisU)
axisV'  = transform.Apply(axisV)
parameterRange' = parameterRange
startAngle' = startAngle
sweepAngle' = sweepAngle
```

输出轴基必须仍然有限且线性无关。位置、`TangentAt` 和各阶导数的数值等价在调用者容差内判断，不能要求浮点逐位相等。变换不会重排参数、反转区间或隐式重映射到 `[0,1]`。

### 5.3 文件与测试

- 新增：`Include/Geometry3d/SCAffineConic3d.h`、`Source/Geometry3d/SCAffineConic3d.cpp`；
- 新增内部：`Source/Detail/AffineConicNumerics.h`；
- 新增测试：`UnitTests/Capabilities/Geometry3d/TestAffineConic3d.cpp`。

测试覆盖恒等变换、旋转、镜像、剪切、X2/Y1 非等比缩放、任意源参数区间、负扫掠、参数区间保持、零长度区间及零导数、非法导数阶数、域外和无效求值可检测性、起点保持、`TangentAt` 和 0～2 阶导数线性变换、退化轴、奇异变换、有限病态可逆变换和大坐标有限性。测试必须确认有限病态可逆矩阵能够产生结果，确认奇异矩阵被拒绝，并断言失败时 `payloadValid=false`。

状态回归必须分别断言：非有限输入曲线字段或变换返回 `InvalidInput + NonFinite`；有限有效输入导致输出溢出或不可表示时返回 `Unknown + Unrepresentable`；无法证明可逆性时返回 `Unknown + NoProof`。三者均不得暴露有效 payload。补充大起始角回归：`center=(0,0,0)`、`axisU=(1,0,0)`、`axisV=(0,1,0)`、`startAngle=2^60`、`sweepAngle=1`、参数域 `[0,1]`，在 `distanceEpsilon=1e-12` 下不得把整段求值为同一点；端点距离应在误差界内等于 `2*sin(0.5)`，一、二阶导数与同一相位公式一致。另测负扫掠、巨大相位与多圈扫掠、相位低位保留和证明失败的状态；参考值使用独立高精度预计算的固定数据，不引入运行时依赖。跨能力用例须覆盖该曲线的 G-03 包围盒、G-05 非共面深度事件及 M3 的 G-04 误差，不能用复现同一舍入错误的求值结果作为唯一验收依据。

## 6. G-03：参数区间保守包围盒

### 6.1 状态接口

新增公共 `Geometry3d/SCCadCurve3d`，作为 CAD 曲线的统一拥有型输入并实现现有 `ISCCurve3d`。它内部复制或拥有正式几何数据，并提供以下工厂；其中 `FromAffineConic` 的声明、定义和头依赖随 M2 的 G-02 一并发布，M1 仅发布其余三个工厂，不声明尚无定义的导出成员：

```text
class GEOMETRY_API SCCadCurve3d final : public ISCCurve3d {
public:
    SCCadCurve3d() = default;
    [[nodiscard]] static SCCadCurve3d FromLineCurve(
        const SCLineCurve3d& curve);
    [[nodiscard]] static SCCadCurve3d FromArcSegment(
        const SCArcSegment3d& arc, SCIntervald parameterRange = {0.0, 1.0});
    [[nodiscard]] static SCCadCurve3d FromAffineConic(
        const SCAffineConic3d& conic);
    [[nodiscard]] static SCCadCurve3d FromNurbs(
        const SCNurbsCurve3d& curve);

    [[nodiscard]] bool IsValid(
        const SCGeometryTolerance3d& tolerance = {}) const override;
    [[nodiscard]] SCIntervald ParameterRange() const override;
    [[nodiscard]] bool IsClosed(
        const SCGeometryTolerance3d& tolerance = {}) const override;
    [[nodiscard]] bool IsPeriodic(
        const SCGeometryTolerance3d& tolerance = {}) const override;
    [[nodiscard]] SCPoint3d PointAt(double parameter) const override;
    [[nodiscard]] SCCurveEval3d Evaluate(
        double parameter, int derivativeOrder = 1) const override;
    [[nodiscard]] SCBox3d Bounds() const override;
    [[nodiscard]] std::unique_ptr<ISCCurve3d> Clone() const override;
};
```

`SCCadCurve3d` 的工厂失败时返回 `IsValid()==false` 的对象，不抛出异常；所有状态入口把该对象视为 `InvalidInput`。`SCArcSegment3d` 作为现有几何数据结构，统一按原生 `[0,1]` 参数解释；当工厂传入其它 `parameterRange` 时，包装器保留该源参数区间，并按 `u=(parameter-parameterRange.min)/(parameterRange.max-parameterRange.min)` 映射到圆弧原生参数。非零区间的一阶、二阶导数分别按 `1/span` 和 `1/span²` 缩放；零长度区间只返回固定点，导数为零。线、圆弧、仿射圆锥曲线和 NURBS 的所有公开求值、包围盒和克隆行为都经过该包装器统一表达。

在 `Core/Measure.h` 增加状态入口，保留现有整曲线 `Bounds()`：

```text
struct SCGeometryCurveBoundsPayload3d {
    SCBox3d box{};
    SCIntervald parameterRange{};
    SCGeometryResultQuality quality{SCGeometryResultQuality::Exact};
    double maxError{0.0};
    bool maxErrorValid{false};
    bool errorProven{false};
    bool coverageProven{false};
};

struct SCGeometryCurveBoundsResult3d {
    SCGeometryOperationState state{SCGeometryOperationState::InvalidInput};
    bool payloadValid{false};
    SCGeometryCurveBoundsPayload3d payload{};
    SCGeometryEvidenceStatus evidence{};
};

[[nodiscard]] GEOMETRY_API SCGeometryCurveBoundsResult3d BoundsWithStatus(
    const ISCCurve3d& curve, const SCIntervald& parameterRange,
    const SCCadGeometryTolerance& tolerance = {});
```

`parameterRange` 必须有限、`min <= max`，且包含于 `curve.ParameterRange()`；不得自动夹取调用者区间。零长度区间返回求值点的退化盒。`payload.parameterRange` 必须逐值保留调用者区间。

`Exact` 和 `Conservative` 均要求返回盒已证明覆盖指定区间的真实曲线，设置 `coverageProven=true`、`maxError=0`、`maxErrorValid=true` 和 `errorProven=true`；前者按解析对象求界，后者允许更宽的保守界，零误差不表示后者是最紧盒。`VerifiedApproximation` 表示先得到近似盒，再以已证明的 `maxError` 在每个坐标的两侧外扩为当前返回盒；该量使用长度单位，表示所需的统一坐标外扩量，不表示最终盒的漏包距离或相对最紧盒的误差，且要求 `coverageProven=true`、`maxErrorValid=true` 和 `errorProven=true`。覆盖证明必须计入浮点舍入和外扩的误差。`UnverifiedApproximation` 设置 `coverageProven=false`、`maxErrorValid=false`、`errorProven=false`，返回 `state=Unknown`。只有 `payloadValid=true`、`state=HasResult`、`coverageProven=true` 且质量为 `Exact`、`Conservative` 或 `VerifiedApproximation` 的盒才能作为空间索引或裁剪的保守界。

### 6.2 分类型实现

- 线曲线：计算区间端点，按每个坐标的线性单调性得到精确界。
- 圆弧和 `SCAffineConic3d`：检查参数区间端点及各坐标导数为零的极值参数；仿射圆锥曲线复用第 5.1 节的稳定相位内核，按相对相位、扫掠和原参数区间定位极值并计入相位误差，不能先形成巨大绝对角度再相减，也不能只检查固定采样点。
- NURBS：按有效 knot span 分片，将输入区间边界插入 Bézier 控制多边形。分片过程必须保留齐次控制点和正权重；对每个有理 Bézier 片段取欧氏控制点凸包的轴对齐盒。还须独立纳入查询闭区间两个端点及区间内各 knot 参数的实际求值点，不能用相邻片段的单侧极限替代实际点值：内部重 knot 按既有求值规则取右侧值，源域最右端取左侧值；周期 NURBS 在 G-07 完成后按其源周期规范参数求值。尤其当查询终点恰为跳变 knot 时，即使右侧 span 与查询区间没有正长度交集，也必须纳入该参数的实际点值。片段界与实际点值的包含证明均计入舍入误差，合并后才能返回 `Conservative`；无法完成覆盖证明时返回 `Unknown`，不得遗漏端点后声明成功。G-03 不沿用 G-05 的位置连续性限制。禁止只遍历整曲线控制点后声称其为子区间精确界。
- M1 先完成 G-07，再发布支持线、圆弧及 NURBS 的 G-03a，周期 NURBS 须通过 G-07 校验；M2 的 G-03b 增加仿射圆锥曲线。M1 阶段内 G-07 尚未完成时不得提前发布“已证明周期区间”能力。
- 无效曲线、容差或参数域返回 `InvalidInput` 并携带对应原因；有效但类型不支持的曲线返回 `Unknown + UnsupportedCurve`，已支持类型无法完成覆盖证明时返回 `Unknown + NoProof`。不以固定采样生成保守结果。

数值核复用 `Source/Detail/CadCurveNumerics.h`，并和 G-04、G-05、G-08 共用区间校验、稳定插值、有限性和 knot span 处理。`BoundsWithStatus(const ISCCurve3d&, ...)` 的正式支持集合固定为 `SCLineCurve3d`、`SCNurbsCurve3d`、`SCAffineConic3d`、包装上述数据及圆弧的 `SCCadCurve3d`，以及递归引用这些正式类型的 `SCTransformedCurve3d`；`SCArcSegment3d` 必须先经 `FromArcSegment` 包装。未知 `ISCCurve3d` 返回 `Unknown + UnsupportedCurve`，不能调用其旧 `Bounds()` 冒充保守结果。span 合并按原参数升序和源 span 索引排序，结果盒合并顺序固定。G-08 的包围盒复用该入口和证明内核，不能另写未经证明的采样界。

### 6.3 测试

新增 `UnitTests/Capabilities/Geometry3d/TestCurveBoundsSampling3d.cpp`，覆盖线、圆弧、仿射圆锥曲线、NURBS 子区间、大坐标、重 knot、非法参数域、零长度区间、不可证明曲线和 `maxError` 语义。测试必须验证真实曲线点全部落入 `Conservative` 盒，而不是只比较采样点；还要验证 `SCCadCurve3d` 各工厂的参数域、克隆所有权、无效对象状态和圆弧非 `[0,1]` 源参数区间。对第 8.3 节的不连续一次 NURBS，查询 `[0,0.5]` 时必须同时覆盖左片段 `z=0` 及实际终点 `PointAt(0.5)=(1,0,2)`；另测 `[0.5,1]`、`[0.5,0.5]`、跳变 knot 位于查询内部、源域最右端及 G-07 周期接缝的实际点值，不能因 G-05 不接纳跳变曲线而跳过 G-03 验收。线、圆弧、NURBS 及其周期参数用例在 M1 验收，圆锥及变换视图相关用例随 M2 的对应类型补充，采样相关用例随 M3 补充，不让 M1 测试引用后续阶段类型。

## 7. G-04：误差受控采样

### 7.1 结果和误差定义

统一三维曲线采样接口使用 `SCCadCurve3d`，使线、圆弧、仿射圆锥曲线和 NURBS 具有同一参数及所有权语义：

```text
struct SCCurveSample3d {
    double parameter{0.0};
    bool canonicalEndpoint{false};
    SCPoint3d point{};
};

struct SCCurveSamplingOptions {
    bool repeatPeriodicStart{false};
};

struct SCCurveSamplingPayload3d {
    std::vector<SCCurveSample3d> samples{};
    SCIntervald parameterRange{};
    SCGeometryResultQuality quality{SCGeometryResultQuality::Exact};
    double achievedError{0.0};
    bool achievedErrorValid{false};
    bool errorProven{false};
};

struct SCCurveSamplingResult3d {
    SCGeometryOperationState state{SCGeometryOperationState::InvalidInput};
    bool payloadValid{false};
    SCCurveSamplingPayload3d payload{};
    SCGeometryEvidenceStatus evidence{};
};

[[nodiscard]] GEOMETRY_API SCCurveSamplingResult3d SampleCurve(
    const SCCadCurve3d& curve, const SCIntervald& parameterRange,
    double maxPhysicalError, std::size_t maxSamples,
    const SCCadGeometryTolerance& tolerance = {},
    const SCCurveSamplingOptions& options = {});
```

`parameterRange` 的有限性和包含关系与 G-03 相同。`maxPhysicalError` 必须有限且非负；`maxPhysicalError==0` 只对解析线段或其它可证明直线结果返回精确成功，非线性曲线无法满足时返回 `Unknown`。`maxSamples` 约束最终输出样本数，非零区间至少为 2；达到上限时不得追加超预算样本。非周期曲线和周期子区间包含首尾样本；完整周期的端点规则按下一段执行。`payload.parameterRange` 保留原区间，所有输出样本参数均按原始参数严格递增；零长度区间返回一个样本，要求 `maxSamples>=1`。

`repeatPeriodicStart` 只控制已通过周期契约校验的完整周期区间。设置为 `true` 时，最后一个样本保留原始 `parameterRange.max`，其点值与首样本几何等价并标记 `canonicalEndpoint=true`，仍按原始参数严格递增，计入 `maxSamples`；预算不足时返回 `Unknown` 并记录 `SampleBudgetExceeded`。缺省为 `false` 时省略该重复末样本，误差证明仍包含末样本到首样本的隐式闭合弦；实现先证明完整区间，再省略重复末样本，不能漏掉接缝区间。周期子区间和非周期曲线始终保留真实末端点，不能因该选项追加规范起点或改变几何路径。

误差指标是“曲线到端点折线的最大弦偏差上界”，不是对称 Hausdorff 距离。证明对象必须是最终输出样本按参数连接的折线，包括去重后的弦段及完整周期缺省模式的隐式闭合弦，不能沿用已被删除样本对应的旧弦段误差。`HasResult` 要求 `achievedErrorValid=true`、`errorProven=true`，且计入求值和舍入误差后的有限非负上界 `achievedError <= maxPhysicalError`。`achievedError` 只有在 `achievedErrorValid=true` 时可读；`errorProven=false` 时不能把该字段解释为已达到的误差。曲线到弦段的上界必须由解析公式或有理 Bézier 控制点凸包证明。

### 7.2 细分策略

- 线曲线直接返回端点；
- 圆弧根据半径、扫掠角和弦偏差公式计算初始分段，再按实际参数区间校验；
- 仿射圆锥曲线使用参数导数和有理 Bézier/凸包上界递归细分；
- NURBS 逐有效 knot span 转为有理 Bézier 区间，使用控制多边形到端点弦的距离上界；
- 每次细分前检查 `maxSamples` 和 `maxSubdivisionDepth`，预算耗尽分别记录 `SampleBudgetExceeded` 或 `SubdivisionDepthExceeded`；
- 样本去重按参数升序确定性执行，保留原始参数值，不从样本序号反推参数。同一原始参数的重复候选须确认点值一致后合并；不同参数不能仅凭位置相近而删除。拟删除中间样本时，须针对合并后的参数区间、实际保留端点和新弦段重新证明误差满足 `maxPhysicalError`，并更新最终折线的误差上界；证明失败则保留原样本及已有证明。首尾样本仍遵守第 7.1 节的端点规则，不能通过位置去重删除必需端点；
- G-07 完成后，周期 NURBS 的计算先通过 `NormalizeParameter` 取得规范参数，但样本输出保留原始参数；完整周期的重复末样本保留原始终点并设置 `canonicalEndpoint=true`。首点是否重复只由 `SCCurveSamplingOptions::repeatPeriodicStart` 决定，子区间不强制闭合。

输入无效时 `payloadValid=false`。最终输出折线的误差无法证明或其已证明上界仍超过 `maxPhysicalError` 时，不得返回 `HasResult`；可在原预算内继续细分，预算耗尽或无法完成证明且样本存在时，返回 `payloadValid=true`、`state=Unknown`、`quality=UnverifiedApproximation`，`evidence.reasons` 至少包含 `NoProof`、`SampleBudgetExceeded` 或 `SubdivisionDepthExceeded` 之一。

### 7.3 测试

新增 `UnitTests/Capabilities/Geometry3d/TestCurveSampling3d.cpp`，覆盖误差预算、端点计数、样本上限、零长度区间、零误差、圆弧极值、仿射剪切、NURBS 重 knot、有理权重、参数值输出、细分深度耗尽、达到预算但无法证明误差、周期接缝、`repeatPeriodicStart` 计数以及所有输入非有限场景。测试必须验证选项缺省时不重复首点，启用选项且预算充足时只增加一个保留原始终点参数的几何等价首点，原始参数仍严格递增，并验证缺省模式下隐式闭合弦的误差及周期子区间不强制闭合。补充去重回归：一次连续 NURBS 的 knots 为 `[0,0,1,2,2]`、控制点为 `[(0,0,0),(2^-20,2^-20,0),(1,0,0)]`、权重全为 1，取完整区间 `[0,2]`、`distanceEpsilon=2^-18`、`maxPhysicalError=2^-24` 和 `maxSamples=3`。中间样本虽位于起点的位置容差内，删除后新弦偏差仍超过采样误差预算，必须保留；不能以删除前的零弦偏差为两端点输出声明成功。另测可证明安全的中间样本删除、删除后的上界更新及重验失败时保留原样本和证明，所有成功断言均针对最终折线。

## 8. G-05：三维深度区间裁剪

### 8.1 输入输出

G-05 直接处理三维曲线与深度方向，不引入二维裁剪区域模型。公开入口使用 `SCCadCurve3d`，支持线、`SCArcSegment3d` 包装器、`SCAffineConic3d` 和在源参数域上位置连续的 NURBS；未知 `ISCCurve3d` 不得绕过该封装进入裁剪算法。合法 NURBS 可以在内部 knot 处不连续，不能从 `IsValid()` 推导出裁剪所需的连续性。G-05 必须检查内部 knot 的左右极限和该参数的实际点值；重数达到 `degree+1` 时只有证明三者一致才接纳，不能仅因位置差落入距离容差就认定连续。确认位置跳变时返回 `Unknown + UnsupportedCurve`，连续性无法证明时返回 `Unknown + NoProof`，两者均为 `payloadValid=false`。保留既有 NURBS 合法性规则，不隐式连接跳变，也不把半开可见集强行写成闭区间。

```text
enum class SCCurveDepthBoundarySource : std::uint32_t {
    None = 0,
    SourceStart = 1u << 0,
    SourceEnd = 1u << 1,
    NearDepth = 1u << 2,
    FarDepth = 1u << 3,
    CoPlanarStart = 1u << 4,
    CoPlanarEnd = 1u << 5
};

struct SCCurveDepthClipBoundary3d {
    double parameter{0.0};
    SCCurveDepthBoundarySource source{SCCurveDepthBoundarySource::None};
    double errorBound{0.0};
    bool errorBoundValid{false};
    bool verified{false};
};

struct SCCurveDepthVisibleInterval3d {
    SCIntervald parameterRange{};
    std::optional<std::size_t> startBoundaryIndex{};
    std::optional<std::size_t> endBoundaryIndex{};
};

struct SCCurveDepthClipPayload3d {
    std::vector<SCCurveDepthVisibleInterval3d> visibleIntervals{};
    std::vector<SCCurveDepthClipBoundary3d> boundaries{};
    SCGeometryResultQuality quality{SCGeometryResultQuality::Exact};
    std::vector<SCIntervald> uncertainParameterRanges{};
};

struct SCCurveDepthClipResult3d {
    SCGeometryOperationState state{SCGeometryOperationState::InvalidInput};
    bool payloadValid{false};
    SCCurveDepthClipPayload3d payload{};
    SCGeometryEvidenceStatus evidence{};
};

[[nodiscard]] GEOMETRY_API SCCurveDepthClipResult3d
ClipCurveToDepthRangeWithStatus(
    const SCCadCurve3d& sourceCurve,
    const SCPoint3d& depthOrigin,
    const SCVector3d& unitDepthDirection,
    double nearDepthMm, double farDepthMm,
    const SCCadGeometryTolerance& tolerance = {});
```

深度函数固定为 `depth(t) = Dot(sourceCurve.PointAt(t) - depthOrigin, unitDepthDirection)`。输入曲线、深度原点、单位深度方向、近远裁剪值和容差必须有限且有效，`nearDepthMm <= farDepthMm`；方向须通过第 3.3 节的非零范数和单位长度检查，不能由接口隐式改写。`visibleIntervals[i].parameterRange` 是源曲线原参数域中的闭区间，区间内每个点均须已证明可见，按参数升序返回、互不重叠；仅在证明合并后的整个区间仍可见时合并相邻区间，不能跨越不可见段或边界不确定带。已证明可见的孤立点必须保留为 `[t,t]`，不能由“没有非零长度可见区间”推导出 `NoResult`。

`boundaries` 是本结果内的唯一边界索引域，`startBoundaryIndex/endBoundaryIndex` 只能引用该数组的有效下标。`source` 是位掩码，`NearDepth`、`FarDepth` 表示深度平面事件，`SourceStart`、`SourceEnd` 表示源参数端点，`CoPlanarStart`、`CoPlanarEnd` 表示连续共面可见段的端点，按底层 `std::uint32_t` 位或保留全部来源。边界数组按原始参数、来源位值和候选事件顺序稳定排序。仅证明属于同一真实事件的重复候选才能合并，代表参数优先选择与该事件精确重合的源端点，否则选择首个候选参数；误差上界覆盖该事件各候选的认证根区间及所关联输出区间端点，`verified` 为所有来源验证结果的逻辑与，任一误差未知则 `errorBoundValid=false`。`errorBound` 使用源参数单位，仅在 `errorBoundValid=true` 时可读取；源端点误差为零。精确区间的端点参数须等于所引用边界的参数；近似区间的安全端点可不同于事件代表参数，但必须落在该事件的已证明误差范围内。孤立点 `[t,t]` 的两个边界索引引用同一个已验证事件；近远深度相等时该事件同时保留 `NearDepth | FarDepth`，若又是源端点则继续叠加相应来源位。周期域的原始首尾端点是两个边界事件，不因规范几何点相同而合并。

`quality` 只使用 `Exact` 或 `VerifiedApproximation`。`Exact` 要求 `visibleIntervals` 精确表示全部可见参数，`uncertainParameterRanges` 为空；作为可见区间端点的真实事件须已精确定位，不能用非零根误差冒充精确边界。`VerifiedApproximation` 用于所有真实事件已完整计数和隔离、但部分边界只能近似定位的情况：`visibleIntervals` 只包含已证明可见的闭区间，另将全部尚未确认可见性的边界参数带保存在 `uncertainParameterRanges`。真实可见集减去这些已证明区间后，必须包含于该数组的并集；带外不得漏掉可见参数。数组按原始参数升序排列并位于源域内，不同真实事件的带须能分别隔离，不能通过合并参数带掩盖不同根。

每个边界的 `errorBound` 须有限且非负，非零误差须满足 `errorBound <= tolerance.geometry.parameterEpsilon`。对应不确定带须覆盖认证根区间，并包含于以该边界 `parameter` 为中心、`errorBound` 为半径且裁至源域的范围内，端点向外舍入并计入误差；每个带只能关联同一个真实事件，不能包含尚未分离的不同根。还须通过 G-03 保守盒或等价区间证明，确认整个参数带内曲线点集的空间直径不超过 `tolerance.geometry.distanceEpsilon`，两项验收均计入舍入误差。参数误差达标或根回代残差达标均不能单独替代上述证明。相关容差为零时只能接受对应零误差；预算内无法同时满足根唯一性、误差和覆盖条件时返回 `Unknown + NoProof`、`payloadValid=false`。不确定带中的近似根不能直接输出为可见单点或传给 G-08 作为已证明区间；该限制适用于一般非精确根及孤立相切根。

已完成操作的状态和质量规则如下：

- `HasResult`：`payloadValid=true`，所有事件及区间分区均有完备证明，`evidence.negativeCompleteness=Verified`；`quality=Exact` 时可见集完整且至少有一个可见区间，`quality=VerifiedApproximation` 时所有未确定部分均由通过双重误差验收的非空 `uncertainParameterRanges` 覆盖，已证明可见区间可以为空。这里的完备证据证明没有遗漏事件或未覆盖的不确定范围，不能将近似结果解释为精确可见集；
- `NoResult`：已证明整个源参数域不可见，`payloadValid=true`、`quality=Exact`、`evidence.negativeCompleteness=Verified`，可见区间和不确定带均为空；只要存在边界不确定带就不得返回 `NoResult`；
- `Unknown`：根个数或分离关系未证明、连续共面段无法转换、输入类型不支持、预算耗尽、误差超限或覆盖证据不完整，`payloadValid=false`；已找到的部分事件不得作为已完成裁剪结果暴露。

### 8.2 算法流程

1. 校验曲线、深度原点、单位深度方向、近远值和容差；检查曲线参数域有限、非降序并保留源参数语义。对 NURBS 执行第 8.1 节的位置连续性准入检查，失败时立即返回相应 `Unknown`，不进入仅支持闭区间的输出流程。
2. 按曲线类型处理深度函数：线曲线使用线性区间求解，圆弧使用三角函数区间求解，`SCAffineConic3d` 使用其参数表达式和导数极值，NURBS 按 knot span 进行区间界和根隔离。所有候选根须回代 `depth(t)` 和曲线点，并证明根的存在性、个数及认证参数区间；残差满足容差不等于根已精确定位。非精确边界按第 8.1 节建立参数带并验证参数、空间两种误差。
3. `IntersectAllPlaneCurveWithStatus` 只能作为内部候选交点辅助函数；它不得成为 G-05 的公开输入或结果契约，也不能替代深度函数的完整性证明。
4. 加入源参数端点和近远深度事件，按原始参数升序稳定排序。仅在证明多个候选对应同一真实根或同一源端点事件时合并，用来源位保留全部来源、误差界和验证状态；`parameterEpsilon` 只作为候选比较阈值，不能用于判定两个不同根相同。含多个真实根的根簇必须继续隔离，保留各根及其间参数区间；根数、顺序或分离关系在预算内无法证明时返回 `Unknown + NoProof`、`payloadValid=false`。原始首尾端点分别保留；代表参数及误差界按第 8.1 节处理，不得把邻近但未与根精确重合的源端点吸附到根上。
5. 在根隔离与事件完整性已证明的前提下，对相邻精确事件或已分离参数带之间的区间取内部测试参数，按深度闭区间 `[nearDepthMm, farDepthMm]` 判断可见性。输出非零长度闭区间前须证明其两个端点和整个区间可见；非精确根只取已证明可见侧的安全带端点，未确定部分留在 `uncertainParameterRanges`，不能向外扩成可见区间。独立判定精确事件点，每个已证明可见且未被区间覆盖的事件点生成 `[t,t]`，包括相切点、近远深度相等时的交点和孤立可见源端点；近似根不得直接生成可见单点。零长度源参数域按单个事件判定。带外可见性或闭合性无法证明时返回 `Unknown + NoProof`、`payloadValid=false`。对共面连续段保留连续区间及其 `CoPlanarStart/CoPlanarEnd` 证据，不把连续事件压缩为单点。
6. 收集全部已证明可见区间、孤立点和边界不确定带后，合并相邻且整个并集已证明可见的区间，建立到边界数组的索引；检查闭合、排序、不重叠、索引、质量和不确定带覆盖关系后，按第 8.1 节选择状态。只有全部事件及事件间区间均已证明不可见且没有不确定带时才返回 `NoResult`。`maxRootIsolationIterations` 计数一次调用中所有 span、近远平面及候选根的根隔离迭代总数，`maxRootIsolationNodes` 计数累计创建的根隔离节点，不能在 span 或平面切换时重置。任一预算耗尽时返回 `Unknown`、`payloadValid=false`，并携带 `SearchIncomplete | NoProof`；已发现事件不得作为可读取的部分 payload 返回。

G-05 的已完成结果直接提供给 Quantity。`quality=Exact` 的完整可见区间和边界证据可以进入 G-08 正式捕捉流程；`VerifiedApproximation` 仅允许将已证明可见的区间交给 G-08 作近似预览，保留全部不确定带及缺口标记，不把带内点作为已证明可见点。G-05 不生成二维 fragment，也不复制投影、捕捉或最近点算法。

### 8.3 测试

新增 `UnitTests/Capabilities/Geometry3d/TestCurveDepthClipping3d.cpp`，覆盖线、圆弧、仿射圆锥曲线、NURBS、近远值相等、闭区间端点、共面连续段、源端点事件、近远深度平面事件、相切、多个可见区间、相邻区间合并、零长度区间、周期参数、非法单位方向、非有限输入、根隔离预算耗尽、未验证证据和 `IntersectAllPlaneCurveWithStatus` 仅作为内部辅助的接口边界。必须加入：一次 NURBS、knots 为 `[0,0,0.5,0.5,1,1]`、四个控制点为 `[(0,0,0),(1,0,0),(1,0,2),(2,0,2)]`、权重全为 1、深度方向为正 Z 且原点为零，深度范围 `[0,1]` 的真实可见集为 `[0,0.5)`，断言返回 `Unknown + UnsupportedCurve`、`payloadValid=false`，并保留该曲线原有的合法性；另测连续的 C0 重 knot 接纳以及连续性未证明时的 `NoProof`。对 `P(t)=(0,0,t)`、参数域 `[-1,1]`、深度范围 `[0,0]`，必须得到唯一 `[0,0]` 和同一边界索引上的近远来源位；相切孤立点、孤立源端点及零长度可见源域也必须保留。测试必须断言完整结果的区间闭合、排序、非重叠、边界索引有效、来源类型完整，不跨越短不可见间隔，以及不完整结果不会暴露为可消费 payload。

补充固定回归：在 `[0,1]` 上令 `depth(t)=(t-a)(t-b)`、`a=1/2`、`b=1/2+2^-20`、深度范围 `[-1,0]`、`parameterEpsilon=2^-19`，断言两根及真实可见段 `[a,b]` 不会被合并成单点；同一根的重复候选可合并，无法分离不同根时返回 `Unknown`。对 `depth(t)=t*t`、参数域 `[1,2]`、深度范围 `[2,4]` 的非精确根 `sqrt(2)`，断言近似结果显式保留不确定带、已证明可见区间不包含隐藏侧、带外无遗漏、两种误差均达标，另以深度范围 `[2,2]` 验证只有不确定带、已证明可见区间为空时也不误报 `NoResult`；误差超限、空间直径未证明或零容差无法满足时返回 `Unknown`；另测 `parameterEpsilon=0` 时源域 `[2,4]` 上归一化参数 `1/2` 映射得到精确参数 `3`，返回零误差 `Exact` 孤立点；非可表示根返回 `Unknown` 且不暴露 payload。

## 9. G-06：CAD 几何质量校验

### 9.1 公共校验结果

CAD 校验枚举、位置和结果结构声明在 `Core/CadGeometryTypes.h`，由 `Core/Validation.h` 包含并提供显式入口，不复用无区分的 `Validate` 重载。类型定义顺序如下：

```text
enum class SCCadGeometryValidationIssue : std::uint16_t {
    None,
    NonFinite,
    InvalidNormal,
    InvalidBasis,
    SingularTransform,
    IllConditionedTransform,
    Degenerate,
    InvalidParameterRange,
    InvalidKnot,
    InvalidWeight,
    PeriodicContractInvalid,
    InvalidTolerance
};

struct SCCadGeometryValidationLocation {
    std::optional<std::size_t> objectIndex{};
    std::optional<std::size_t> subobjectIndex{};
    std::optional<std::size_t> coordinateIndex{};
    std::optional<std::size_t> controlPointIndex{};
    std::optional<std::size_t> knotIndex{};
    std::optional<std::size_t> weightIndex{};
    std::optional<double> parameter{};
};

struct SCCadGeometryValidationPayload {
    bool valid{false};
    SCCadGeometryValidationIssue issue{SCCadGeometryValidationIssue::None};
    SCCadGeometryValidationLocation location{};
};

struct SCCadGeometryValidationResult {
    SCGeometryOperationState state{SCGeometryOperationState::InvalidInput};
    bool payloadValid{false};
    SCCadGeometryValidationPayload payload{};
    SCGeometryEvidenceStatus evidence{};
};
```

位置字段均为零基索引；`coordinateIndex` 对点和向量按分量顺序编号，对 `SCTransform3d` 先按行优先编号 3×3 线性矩阵的 0～8 项，再将平移 x/y/z 编为 9～11。只返回按对象遍历顺序发现的第一个错误，后续错误由专门的全量诊断入口另行扩展。

公开入口使用显式名称和完整类型；以下为 M2 完成后的接口集合，其中 `SCAffineConic3d` 重载随 M2 的 G-06b 发布，其余三维重载和下述二维重载属于 M1 的 G-06a。M1 的公共头和实现不依赖尚未发布的圆锥曲线头：

```text
[[nodiscard]] GEOMETRY_API SCCadGeometryValidationResult
ValidateCadGeometry(const SCPoint3d&, const SCCadGeometryTolerance&);
[[nodiscard]] GEOMETRY_API SCCadGeometryValidationResult
ValidateCadGeometry(const SCVector3d&, const SCCadGeometryTolerance&);
[[nodiscard]] GEOMETRY_API SCCadGeometryValidationResult
ValidateCadGeometry(const SCTransform3d&, const SCCadGeometryTolerance&);
[[nodiscard]] GEOMETRY_API SCCadGeometryValidationResult
ValidateCadGeometry(const SCArcSegment3d&, const SCCadGeometryTolerance&);
[[nodiscard]] GEOMETRY_API SCCadGeometryValidationResult
ValidateCadGeometry(const SCAffineConic3d&, const SCCadGeometryTolerance&);
[[nodiscard]] GEOMETRY_API SCCadGeometryValidationResult
ValidateCadGeometry(const SCNurbsCurve3d&, const SCCadGeometryTolerance&);
```

二维点、二维向量和 `SCArcSegment2d` 提供同名同返回类型的二维重载；所有重载均为 `const` 引用输入、无异常输出，失败事实写入 `state`、`payload` 和 `evidence`。

校验操作完成但对象非法时返回 `state=HasResult`、`payloadValid=true`、`payload.valid=false`，并提供 issue/location/reasons；校验参数或句柄无法读取、或校验容差不合法时返回 `InvalidInput`；可读取但非法的被校验对象仍按 `payload.valid=false` 报告。上述规则只用于当前版本已发布的重载；未到发布阶段的类型重载不提前声明，也不以恒定成功或将合法对象标为非法的实现占位。已发布重载内无法完成证明时返回 `Unknown + NoProof`、`payloadValid=false`；未支持的曲线类型按 G-03/G-05 的 `Unknown + UnsupportedCurve` 契约处理。NURBS 周期校验复用 G-07 的内部校验核及基础数据校验，不反向调用包含周期校验的公开重载形成递归。

### 9.2 校验范围

必须覆盖：

- 点、向量、角度、半径、中心和参数的有限性；
- 单位向量、正交基、线性无关基和法向；
- `SCTransform3d` 的有限性、可逆性和相对病态；
- 零弦长、零半径、退化扫掠和退化参数区间；
- NURBS 控制点、权重数量、正有限权重、knot 有限性、非递减性、单 knot 重数不超过 `degree+1` 和有效域；合法的内部 `degree+1` 重 knot 不因可能存在位置跳变而被统一判为非法，G-05 另行执行连续性准入；
- 参数区间、扫掠角、闭合性和周期契约。

矩阵病态判断不能复用 `SCMatrix3d::Inverse(eps)` 的绝对行列式阈值，也不能形成普通 `double` 的 `AᵀA` 再把其零特征值当作数学奇异。秩判定不得依赖未认证的近似主元：先识别可直接证明的零/重复行列，再按每行二次幂可逆缩放矩阵并用浮点展开计算精确行列式符号；任何中间项下溢或不可表示时返回 `Unknown + NoProof`。相对条件数只在可证明的界内分类：良态结论使用行列式绝对值下界及 Frobenius 范数上界，病态结论使用非零候选向量的残差上界及分母下界；对角/置换对角矩阵通过尾数和指数比较阈值。证据不能区分阈值两侧时返回 `Unknown + NoProof`。不使用未经认证的近似奇异值估算作为可逆性或病态分类的证明来源。

使用：

```text
秩验证确认 sigmaMin 为零                         -> SingularTransform
确认非奇异且 sigmaMin/sigmaMax <= relativeSingularValueEpsilon -> IllConditionedTransform（仅诊断）
确认非奇异且未触发上述相对阈值                   -> 可逆且未触发病态诊断
```

`SCMatrix3d::Inverse(eps)` 继续保持现有绝对容差语义。相对阈值比较直接使用尾数和指数，不能先把比值转换为可能下溢的 `double`；必须区分确认奇异、确认可逆但病态、无法证明三种结果。`diag(1e-300,1,1)` 必须诊断为可逆但病态，不能因平方下溢判为奇异；已确认奇异时才使用 `SingularTransform`，数值无法证明时使用 `Unknown + NoProof`。G-02 对确认可逆但病态的矩阵继续变换，无法证明可逆性时返回 `Unknown + NoProof` 而非错误拒绝为奇异。G-08 的前向屏幕变换只使用有限性检查，详见第 11 节。

### 9.3 测试

新增 `UnitTests/Capabilities/Core/TestCadGeometryValidation.cpp`，覆盖有限性、零法向和零深度方向、非单位法向、非正交或共线基、病态矩阵、不可逆矩阵、极端尺度矩阵、零弦长、零半径、非法 knot、零/负/非有限 weight、非法参数区间、零长度区间、周期契约和位置索引。断言 `unitLengthEpsilon=1` 及更大值均为非法容差，合法容差下零向量始终拒绝且不进入归一化。测试固定第一个错误和矩阵算法在尺度缩放前后的分类一致性。M1 验收 G-06a 和 G-07 的周期校验闭环及无法证明时的状态；M2 再增加 G-06b 圆锥校验，公共头和包消费者在各自里程碑只引用已发布的重载。

## 10. G-07：NURBS 周期参数契约

### 10.1 参数规则

在 M1 的 G-03a 及完整 G-06a 交付前，为 `SCNurbsCurve3d` 增加显式参数规范化和周期校验结果；这些入口和其内部数值核属于 M1，不再等待 M3：

```text
struct SCNurbsParameterPayload {
    double inputParameter{0.0};
    double parameter{0.0};
    bool wrapped{false};
    bool canonicalEndpoint{false};
};

struct SCNurbsParameterResult {
    SCGeometryOperationState state{SCGeometryOperationState::InvalidInput};
    bool payloadValid{false};
    SCNurbsParameterPayload payload{};
    SCGeometryEvidenceStatus evidence{};
};

SCNurbsParameterResult NormalizeParameter(
    double parameter, const SCCadGeometryTolerance& tolerance = {}) const;
SCCadGeometryValidationResult ValidatePeriodicContract(
    const SCCadGeometryTolerance& tolerance = {}) const;
```

有效参数域继续由 `knots[degree]` 到 `knots[controlPoints.size()]` 定义，周期长度为该区间长度。非周期对象的 `NormalizeParameter` 只接受有限域内参数并原值透传，`inputParameter=parameter`、`wrapped=false`、`canonicalEndpoint=false`；域外返回 `InvalidInput + InvalidParameterRange`，不使用端点容差放宽输入域，也不改变直接 `PointAt/Evaluate` 的端点夹取语义。周期对象使用规范半开域 `[start,end)`：该域内的每个参数均原值透传，原始闭域中精确等于 `end` 的端点映射到 `start`；域外有限参数按正周期稳定取模折返，精确落在接缝时返回 `start`。`parameterEpsilon` 只用于校验或事件比较，不参与参数吸附，即使其大于等于周期也不能把端点邻域映射为同一点。`inputParameter` 始终保留原始输入，`parameter` 是规范参数，`canonicalEndpoint` 当且仅当规范参数等于 `start`，`wrapped` 当且仅当规范参数与输入逐值不等。`SCIntervald` 仍是数值闭区间，`ParameterRange()` 继续保留原始 `end`。标量参数允许跨多个周期，差值、周期或可靠折返不可表示时返回 `Unknown + Unrepresentable`，不得通过接缝吸附伪造成功；G-03～G-05 的区间只接受包含于 `ParameterRange()` 的单个数值区间，不隐式展开多周期区间。

为保持当前 1.x 兼容性，已有 `PointAt/Evaluate` 的直接调用继续沿当前规则处理：有限域外参数夹到有效端点，非有限参数返回无效求值。G-03～G-05 以及新的 CAD 采样和捕捉适配器必须先调用 `NormalizeParameter`，再用同一规范参数计算点与各阶导数；域内非接缝参数不能因容差改变，因此 G-03 的零长度区间仍对应实际曲线点，G-08 的点值和导数保持一致。业务结果参数仍保留输入参数顺序和原始区间端点。周期折返是 CAD 参数契约，不会静默改变现有直接求值入口。

周期契约校验至少检查：有效域、有限正周期、周期声明与几何闭合点、首尾可用导数阶数的一致性、knot 和控制点的周期结构。对 `periodic=true` 的对象，`NormalizeParameter` 必须区分 `ValidatePeriodicContract` 的结果：仅当 `state=HasResult`、`payloadValid=true` 且 `payload.valid=true` 时允许规范化；校验完成且 `payloadValid=true`、`payload.valid=false`，确认周期契约非法时，返回 `InvalidInput + PeriodicContractInvalid`、`payloadValid=false`；校验无法完成证明时，保留 `Unknown` 及原始失败原因（如 `NoProof`），返回 `payloadValid=false`，不能改写为已确认非法或继续规范化。校验本身因非法容差等返回 `InvalidInput` 时，沿用对应失败原因。G-03～G-05 和 G-08 消费规范化结果时遵循同一状态及原因传播规则。`IsPeriodic()` 仍只表示构造声明，不等同于周期契约通过。

采样、参数区间包围盒和裁剪必须使用同一规范化入口，但不能先规范化区间两端再把完整周期误判为零长度区间；内部按原始参数拆分 span 和接缝，仅求值时使用规范参数。采样是否保留重复几何端点由 G-04 选项决定，包围盒可去重几何候选点；裁剪按原始参数排序和去重，原始 `start/end` 事件及其来源分别保留。

### 10.2 兼容边界

`IsPeriodic()` 的公开符号保留，并在 `SCNurbsCurve3d.h` 注释中明确其含义是“周期声明是否存在”。现有 `PointAt/Evaluate` 的夹取语义保持不变；新增 `NormalizeParameter` 是周期 CAD 运算的唯一入口。实现阶段必须同步更新 `docs/审查整改/H6NURBS接口说明.md`，说明周期对象的直接求值兼容语义和 CAD 规范参数语义，避免两份文档冲突。

### 10.3 测试

在现有 `UnitTests/Capabilities/Geometry3d/TestNurbsNumerics3d.cpp` 或新文件中增加：非周期域内透传与域外拒绝、周期域折返、`inputParameter` 和标志位、原始首尾事件保留、精确 `start/end` 规范化、重 knot、闭合点、首尾导数、域外直接求值兼容行为、非法周期声明、大参数折返、跨多个周期、采样与包围盒使用相同规范化规则。必须断言紧邻起点和终点的域内参数逐值透传，`parameterEpsilon` 大于等于周期时仍不吸附，G-03 邻近端点的零长度盒包含实际点，完整周期不塌缩为单点，G-08 的邻近接缝点值与导数使用同一规范参数；无法可靠折返时返回 `Unknown + Unrepresentable`。补充周期校验结果传播用例：仅校验操作完成且对象有效时允许规范化；校验完成但确认周期契约非法时返回 `InvalidInput + PeriodicContractInvalid`；无法完成证明时保留 `Unknown + NoProof`，不得转成非法输入或成功，两个失败分支均为 `payloadValid=false`。G-03～G-05 和 G-08 的跨能力用例须断言同一失败状态及原因得到保留。上述周期校验结果分支在 M1 验收。本节规范化、周期校验及 G-03 包围盒一致性在 M1 验收；G-05/G-08 的周期裁剪、点值和导数一致性在 M2 验收，G-04 的周期采样在 M3 验收，各阶段测试只调用当时已发布入口。

## 11. G-08：保参数域变换曲线视图

### 11.1 视图类型和唯一入口

新增 `Geometry3d/SCTransformedCurve3d`，以 `class GEOMETRY_API SCTransformedCurve3d : public ISCCurve3d` 声明，所有在实现文件中定义的公开成员均通过类级宏导出。内部持有源曲线的拥有型克隆、保留参数区间和 `SCTransform3d`。默认构造产生无效对象；正式构造入口固定为：

```text
SCTransformedCurve3d() = default;
SCTransformedCurve3d(
    std::unique_ptr<ISCCurve3d> sourceCurve,
    const SCIntervald& retainedRange, const SCTransform3d& worldToLogical,
    const SCCadGeometryTolerance& tolerance = {});
```

构造函数接管非空 `std::unique_ptr<ISCCurve3d>`，内部转为只读拥有型源曲线，保存有限闭区间和有限前向变换；无效输入生成无效对象。状态工厂校验调用者输入后，从 `sourceCurve.Clone()` 取得独立克隆，将相同容差与克隆一并交给构造函数，不能保存调用者对象的借用指针。成功 payload 的动态类型必须是 `SCTransformedCurve3d`，`SCTransformedCurvePayload3d::curve` 指向其独立拥有的常量视图。

```text
struct SCTransformedCurvePayload3d {
    std::shared_ptr<const ISCCurve3d> curve{};
    SCIntervald parameterRange{};
};

struct SCTransformedCurveEvaluationResult3d {
    SCGeometryOperationState state{SCGeometryOperationState::InvalidInput};
    bool payloadValid{false};
    SCCurveEval3d payload{};
    SCGeometryEvidenceStatus evidence{};
};

struct SCTransformCurveParameterRangeResult3d {
    SCGeometryOperationState state{SCGeometryOperationState::InvalidInput};
    bool payloadValid{false};
    SCTransformedCurvePayload3d payload{};
    SCGeometryEvidenceStatus evidence{};
};

[[nodiscard]] GEOMETRY_API SCTransformCurveParameterRangeResult3d
TransformCurveParameterRangeWithStatus(
    const ISCCurve3d& sourceCurve, const SCIntervald& retainedRange,
    const SCTransform3d& worldToLogical,
    const SCCadGeometryTolerance& tolerance = {});
```

`SCTransformedCurve3d` 必须实现 `ISCCurve3d` 的全部虚函数，并额外提供：

```text
[[nodiscard]] SCTransformedCurveEvaluationResult3d
EvaluateWithStatus(double parameter, int derivativeOrder,
                   const SCCadGeometryTolerance& tolerance = {}) const;
[[nodiscard]] SCGeometryCurveBoundsResult3d
BoundsWithStatus(const SCCadGeometryTolerance& tolerance = {}) const;
```

结果 payload 使用 `std::shared_ptr<const ISCCurve3d>`，由工厂把源曲线的 `Clone()` 转为独立拥有对象；源对象生命周期不影响结果。payload 中的指针必须指向 `SCTransformedCurve3d` 实例，变换和保留区间存储在该实例中；`SCTransformedCurve3d::Clone()` 再复制源曲线、保留区间、变换和有效性语义。

### 11.2 输入和求值契约

以下输入问题返回 `InvalidInput` 且 `payloadValid=false`，构造函数也将对应输入保存为无效对象：

- CAD 容差非法或 `sourceCurve.IsValid(tolerance.geometry)` 失败；
- `retainedRange` 不是有限闭区间；
- `retainedRange` 不包含于 `sourceCurve.ParameterRange()`；周期源曲线保留原始闭区间端点，求值时才使用 G-07 的规范参数；
- `worldToLogical` 或其线性部分包含非有限值；
- 源曲线克隆失败或克隆对象无效；
- 输入曲线包含非有限数据时使用 `InvalidInput + NonFinite`。

有限有效输入在区间边界求值或前向变换中出现不可表示结果时，状态工厂返回 `Unknown + Unrepresentable`、`payloadValid=false`；已支持源类型的状态求值表明相位或求值精度无法证明时，保留 `Unknown + NoProof`、`payloadValid=false`，不能仅由无状态求值的 NaN 将其误标为不可表示。两者都不能归为非法输入；直接构造函数因无状态输出而生成无效对象。

G-08 是前向变换视图，`worldToLogical` **不要求可逆**。逻辑屏幕平面的正交投影可以使用秩二线性矩阵；G-06 的相对病态检查只用于需要求逆的操作和 G-02 的圆锥变换。不可逆但有限的前向变换成功时，证据中不得声称存在逆变换；非有限变换仍返回 `InvalidInput + NonFinite`。

闭合和周期标志按视图语义计算，不直接转发源标志。`IsClosed(tolerance)` 仅在对象、几何容差及两个保留端点的求值均有效，且变换后的两个端点按 `tolerance.distanceEpsilon` 几何重合时返回 `true`；无效或无法求值时返回 `false`。有限奇异变换将开放曲线压为单点时，该视图可以闭合。`IsPeriodic(tolerance)` 仅在对象和容差有效、源周期契约已证明、`retainedRange` 逐值等于源的完整周期参数域且变换后周期关系成立时返回 `true`；普通周期子区间、零长度区间、仅有周期构造声明或周期性未证明时返回 `false`。仅因端点重合或变换后恒为一点，不能新建周期声明；`Clone()` 保持上述判定语义。NURBS 周期契约复用 M1 已交付的 G-07，不得用 `IsPeriodic()` 构造声明代替证明。

成功视图必须满足以下数值恒等式：

```text
view.ParameterRange() == retainedRange
view.PointAt(t) == worldToLogical.Apply(sourceCurve.PointAt(t))
view.Evaluate(t,n).point == worldToLogical.Apply(sourceCurve.Evaluate(t,n).point)
view.Evaluate(t,n).firstDerivative == worldToLogical.Apply(sourceCurve.Evaluate(t,n).firstDerivative)
view.Evaluate(t,n).secondDerivative == worldToLogical.Apply(sourceCurve.Evaluate(t,n).secondDerivative)
```

等式按调用者距离容差逐分量比较，周期源曲线的右侧求值按 G-07 先规范化标量参数，原始保留区间不变。先按原始参数检查 `retainedRange`，再使用底层源 NURBS 的完整周期域规范化；不得以保留区间长度取模，也不得将普通子区间的右端映射到其左端。视图自身 `IsPeriodic()==false` 不取消底层周期 NURBS 的规范化规则；嵌套视图逐层保留同一个原始参数，仅在底层源周期域执行规范化。`EvaluateWithStatus` 对无效对象、非有限或域外参数、非法容差及非 0～2 的 `derivativeOrder` 返回 `InvalidInput`、`payloadValid=false`。有效参数处的源求值或线性变换不可表示时返回 `Unknown + Unrepresentable`、`payloadValid=false`；源状态求值或变换误差无法证明时返回 `Unknown + NoProof`、`payloadValid=false`，不得提升为成功或改写源失败原因；旧 `Evaluate` 返回 `point` 含 NaN、`derivativeOrder=0` 的可检测无效结果，`PointAt` 返回含 NaN 的点，不能返回默认原点。构造成功不等于所有参数处的数值都已预证明有限。

`BoundsWithStatus()` 将源曲线以 `ISCCurve3d` 传给 G-03 的同一状态入口，支持集合与第 6.2 节一致，明确包括正式线曲线、NURBS、`SCAffineConic3d`、`SCCadCurve3d` 和 `SCTransformedCurve3d`；未知类型返回 `Unknown + UnsupportedCurve`，不会借用旧 `Bounds()` 作为证明。消费源盒前检查 G-03 的状态、payload 和覆盖证明，再对八角点施加前向变换并做包含舍入误差的外扩，输出 `quality=Conservative`、`coverageProven=true` 等 G-03 要求的字段；角点或外扩不可表示时返回 `Unknown + Unrepresentable`、`payloadValid=false`。零长度区间返回变换后点盒。旧 `Bounds()` 只在状态为 `HasResult` 时返回有效盒，其余返回无效盒。`ParameterRange()` 必须逐值等于原始 `retainedRange`，不得重映射到 `[0,1]`。

结果状态使用 `SCGeometryOperationState`、`payloadValid` 和 `SCGeometryEvidenceStatus`。只有 `payloadValid=true` 且状态为 `HasResult` 或带有可读取 payload 的 `Unknown` 时，Quantity 才能把 `*payload.curve` 传给 `ProjectPointToCurveWithStatus`；视图可读取不等于最近点已证明，投影结果必须另外满足第 11.3 节的消费条件。

Geometry 必须在 `Source/Core/Projection3d.cpp` 的既有投影内核中识别 `SCCadCurve3d` 和 `SCTransformedCurve3d`，递归取得源类型、保留区间和 NURBS knot span 信息；所有候选、端点和 span 均受原始 `retainedRange` 限制。求解目标是前向变换后的逻辑屏幕距离，不能直接复用世界空间最近点或通过逆变换查询点求解。包装后的线仍走该距离下的解析投影分支，零长度区间及已证明变换后恒为一点的曲线走单点分支；常量曲线选择最小保留参数，以上分支完成全部候选比较后才能设置 `optimality=Verified`。圆弧、仿射圆锥曲线和 NURBS 可复用既有搜索，但未证明全局最优时必须保留 `optimality=Unknown` 和 `NoProof`，搜索未完成时另带 `SearchIncomplete`；不能因包装或找到有限点而提升证据。该处理属于 Geometry 内部投影分派，不增加 Quantity 适配器或第二套最近点算法。

### 11.3 Quantity 接入边界

Quantity 只负责：

1. 调用 `ClipCurveToDepthRangeWithStatus`，提供相机深度原点、单位深度方向、近远深度和 CAD 容差；正式捕捉只消费 `HasResult` 且 `quality=Exact`、无不确定带的完整区间和边界证据。`VerifiedApproximation` 仅将已证明可见区间用于近似预览并保留不确定带和缺口标记；`NoResult` 结束该曲线，`Unknown` 保留缺口状态；
2. 对每个已证明可见的闭区间构造 `worldToLogical`，按上一步的质量条件选择正式捕捉或近似预览；
3. 调用唯一的 `TransformCurveParameterRangeWithStatus`，保留 G-05 返回的原参数区间；
4. 检查状态、证据和曲线 payload；
5. 调用 `ProjectPointToCurveWithStatus`，只传入 `tolerance.geometry`。`unitLengthEpsilon`、`relativeSingularValueEpsilon` 和 `maxSubdivisionDepth` 属于 CAD 校验或搜索预算，不能直接作为投影接口的容差参数。

正式最近点捕捉首先要求 G-05 的 `state=HasResult`、`quality=Exact`、`uncertainParameterRanges.empty()`，并通过其完整性与边界证据检查；再要求投影结果的 `state=HasResult`、`payloadValid=true`、`payload.success=true`、`evidence.hit=Verified`、`evidence.optimality=Verified`，参数位于原始保留区间，且原因不含 `NoProof` 或 `SearchIncomplete`，点和距离通过变换视图回代校验。裁剪为 `VerifiedApproximation` 时，即使已证明可见区间上的投影达到 `optimality=Verified`，也不能宣称对完整真实可见集已得到正式最近点；不确定带不能被忽略。仅命中已验证但最优性未知的结果也只能用于带缺口标记的近似预览。选择整条源曲线的最近点前，每个完整可见区间都必须具备最优性证明，或已由已证明的距离下界排除；不得忽略失败或证据不足的区间后宣称全局最近。`transformedCurveView` 能力位不能替代这些结果证据。

Quantity 不得新增曲线适配器、参数重映射、变换后最近点求解、裁剪区间拼接或临时 `ISCCurve3d` 实现。屏幕投影使用奇异前向变换时，Quantity 不得尝试求逆恢复世界坐标。

### 11.4 测试

新增 `UnitTests/Capabilities/Geometry3d/TestTransformedCurve3d.cpp`，覆盖状态字段、参数区间边界、零长度区间、非有限输入、有限奇异变换、镜像、剪切、点值、0～2 阶导数、单次求值不可表示、包围盒覆盖、克隆所有权语义和投影入口复用。测试必须明确区分“奇异但可前向求值”和“非有限而拒绝”两种结果，并断言：包装线在非等比缩放或剪切后按屏幕距离取得解析最近点及 `hit/optimality=Verified`；区间截短不会返回域外参数；秩退化为常量时返回最小保留参数；包装 NURBS 保留区间内的全部 knot span；普通搜索的 `HasResult + NoProof` 不得通过正式捕捉门槛；多个可见区间中有一个证据不足且未由已证明下界排除时，不得直接宣称整条曲线最近。M2 跨能力验收增加：对已通过 G-07 校验、源域为 `[0,1]` 且 `0.2/0.4` 处点距大于所用 `distanceEpsilon` 的周期 NURBS，恒等变换下保留 `[0.2,0.4]` 必须得到 `IsClosed()==false`、`IsPeriodic()==false`，并保持右端 `0.4` 的实际点与导数；完整周期视图应保留已证明周期性，原始终点 `1` 仍按源域规范到 `0`。另测嵌套子区间不按各层保留区间取模、开放线被有限奇异变换压为单点后闭合但不自动周期化，以及克隆、非法容差和端点求值失败时的标志语义。补充圆锥源相位证明失败的传播用例，断言状态工厂和 `EvaluateWithStatus` 保留 `Unknown + NoProof`、无有效 payload，不误报 `Unrepresentable`，也不进入正式捕捉。

跨能力验收必须覆盖 G-05 的近似边界：不确定带不得传入 G-08 作为已证明可见区间，已证明区间上的解析投影成功也不得绕过裁剪质量门槛；只有精确裁剪与投影证据同时满足第 11.3 节时才允许正式捕捉。

## 11. G-09：任意参数曲线求交

G-09 由 `IntersectCurvesWithStatus` 提供统一入口，输入两条 `ISCCurve3d`、各自原始参数域内的闭区间和三维容差。结果结构 `SCCurveCurveIntersections3dWithStatus` 同时公开 `state`、`payloadValid`、孤立交点、重合区间和 `evidence`。

- 线—线使用参数域裁剪后的解析求交；共线结果返回独立的重合区间，并保留反向参数关系。
- `SCCadCurve3d` 的三维圆弧支持线—圆弧、圆弧—圆弧的解析交点和同圆重合区间；切触点分类为 `Tangent`。
- 同圆重合沿两侧实际参数方向建立对应关系；跨越周期参数接缝时拆分为合法参数区间，整圆—整圆、整圆—部分圆弧及反向参数化均保留方向和端点残差证据。
- 解析求交对圆弧和仿射圆锥曲线按单圈参数域处理；超过一圈的扫掠或查询区间不进入解析完备分支，而是返回 `Unknown` 并保留不完备证据。
- 仿射圆锥的线交使用其参数表达式求解；单段线性 NURBS 可识别为保参数直线。其它 NURBS 和 `SCTransformedCurve3d` 可执行有界二维参数候选搜索，但只有根隔离证据完整时才能输出可消费结果，否则返回 `Unknown`。
- 孤立结果按 `(firstParameter, secondParameter)` 确定性排序；重合结果单独保存两侧参数区间和方向关系，不压缩为离散点。
- 输入无效返回 `InvalidInput + payloadValid=false`；未知曲线类型返回 `Unknown + UnsupportedCurve`；预算耗尽或求值失败返回 `Unknown + payloadValid=false`。`NoResult` 仅在解析分支或保守包围盒证据能够排除交点时返回。

公开容差增加 `maxIntersectionNodes` 和 `maxIntersectionIterations`，用于限制通用曲线求交的种子和迭代预算。能力测试覆盖线—线、线—圆弧、圆弧—圆弧、NURBS、变换曲线、重合区间、参数域校验和预算耗尽；Quantity 只消费完整状态结果，不在自身实现曲线采样求交或参数反算。

## 12. 文件改动清单

### 12.1 新增文件

- `Include/Core/CadGeometry.h`
- `Include/Core/CadGeometryTypes.h`
- `Source/Core/CadGeometry.cpp`
- `Include/Geometry3d/SCCadCurve3d.h`
- `Source/Geometry3d/SCCadCurve3d.cpp`
- `Include/Geometry3d/SCAffineConic3d.h`
- `Source/Geometry3d/SCAffineConic3d.cpp`
- `Include/Geometry3d/SCTransformedCurve3d.h`
- `Source/Geometry3d/SCTransformedCurve3d.cpp`
- `Source/Detail/AffineConicNumerics.h`
- `Source/Detail/CadCurveNumerics.h`
- `UnitTests/Capabilities/Core/TestCadGeometryBulge.cpp`
- `UnitTests/Capabilities/Geometry3d/TestAffineConic3d.cpp`
- `UnitTests/Capabilities/Geometry3d/TestCurveDepthClipping3d.cpp`
- `UnitTests/Capabilities/Geometry3d/TestCurveBoundsSampling3d.cpp`
- `UnitTests/Capabilities/Geometry3d/TestCurveSampling3d.cpp`
- 对应 G-06～G-08 的 `UnitTests/Capabilities` 测试文件。

### 12.2 修改文件

- `Include/Core/GeometryEvidence.h`：追加失败原因和固定枚举位；
- `Include/Core/Measure.h`：包含共享结果类型，增加参数区间包围盒状态入口；
- `Include/Core/Sampling.h`：包含共享采样结果和 `SCCurveSamplingOptions`，增加状态入口并保留旧采样重载；
- `Include/Core/Validation.h`：包含共享校验结果和位置类型，增加 `ValidateCadGeometry` 入口；
- `Source/Core/Projection3d.cpp`：在既有内核中识别 CAD 包装与变换视图，保留区间和 knot span，按前向屏幕距离求解并保留真实的最优性证据；
- `Include/Types/Geometry3d/SCArcSegment3d.h`：明确圆弧几何数据在 `SCCadCurve3d` 中使用 `[0,1]` 原生参数；
- `Include/Geometry3d/SCNurbsCurve3d.h`、`Source/Geometry3d/SCNurbsCurve3d.cpp`：增加周期参数规范化和契约校验，保留现有直接求值兼容语义；
- `Include/Geometry3d/ISCCurve3d.h`：补充新曲线参数域和求值失败语义的公开注释；
- `Include/Geometry.h`：引入正式公共门面；
- `CMakeLists.txt`：分别登记新增公共头、内部头和 `SCGEOMETRY_SOURCES` 中的实现源；
- `UnitTests/CMakeLists.txt`：登记能力测试、结果头独立编译和新增源文件；
- `UnitTests/Support/PublicHeadersCompile.cpp`、`UnitTests/Integration/PackageConsumer/main.cpp`：覆盖新公开接口、状态结构和能力声明；Windows 共享库包消费者须实际调用三种新增曲线的非内联构造或工厂、求值和克隆，验证 DLL 导出及链接，不能仅靠包含头文件验收；
- `docs/审查整改/H6NURBS接口说明.md`：同步周期参数兼容语义；
- Quantity 的 `03-几何展开与二维查询.md` 及缺口标记说明：在对应 Geometry 版本完成后引用正式接口。

能力声明类型放入 `Core/CadGeometryTypes.h`，查询入口放入 `Core/CadGeometry.h`：

```text
struct SCCadGeometryCapabilities {
    std::uint32_t algorithmVersion{1};
    bool bulgeToArc{false};
    bool boundsLineArcNurbs{false};
    bool boundsAffineConic{false};
    bool cadValidation{false};
    bool affineConicTransform{false};
    bool transformedCurveView{false};
    bool controlledSampling{false};
    bool periodicNurbsParameter{false};
    bool curveDepthClipping{false};
};

[[nodiscard]] GEOMETRY_API SCCadGeometryCapabilities GetCadGeometryCapabilities();
```

M1 完成 G-06a、G-07 和 G-03a 并通过对应验收后，打开 `bulgeToArc`、`boundsLineArcNurbs`、`cadValidation` 和 `periodicNurbsParameter`；M2 完成 G-02/G-06b/G-03b/G-05/G-08 后，再打开 `boundsAffineConic`、`affineConicTransform`、`curveDepthClipping` 和 `transformedCurveView`；M3 只新增 `controlledSampling`；M4 增加 `curveCurveIntersection`，完成 G-09 跨能力验收和 Quantity 迁移。`cadValidation` 在 M1 表示 G-06a 的已发布重载，在 M2 起包含新增的 G-06b，调用方按发布文档、`algorithmVersion` 和对应类型能力字段识别支持子集，不能由该位推导出尚未发布的类型可用。`transformedCurveView` 仅声明视图及投影接入能力，不声明所有源类型已有全局最近点证明。同一发布版本的 `algorithmVersion` 必须稳定；从 M1 到 M2、M3 时随支持集合扩充递增，并与版本化接口及支持清单一并记录。各阶段尚未发布的类型和重载不进入公共门面、公共头清单、源文件清单或包消费者调用；新增声明须与其定义在同一里程碑发布。所有新增公开头必须独立编译，尤其要分别覆盖不依赖二维曲线类的 `CadGeometryTypes.h` 和直接包含二维圆弧完整定义的 `CadGeometry.h`；状态结果结构必须加入现有 `HasGeometryResultContract` 静态检查或等价检查。

三个新增曲线类均须直接包含 `Export/GeometryExport.h` 并使用类级 `GEOMETRY_API`，遵循现有 `GEOMETRY_BUILD_DLL/GEOMETRY_USE_DLL` 配置，不以新增全符号自动导出替代正式声明。`curveDepthClipping` 能力位表示支持第 8.1 节的状态和质量合同，不能把 `VerifiedApproximation` 当成正式捕捉准入。

## 13. 实施顺序与提交门槛

### M1

先实现公共状态、G-06a 的基础数据校验、矩阵诊断和内部稳定参数工具，再完成 G-07 的规范化与周期校验，并接通 G-06a 的周期校验重载；之后交付 G-01、`SCCadCurve3d` 的线/圆弧/NURBS 工厂和 G-03a。G-07 的共享结果依赖公共状态头，不依赖 M2 类型或 G-05/G-08。M1 必须能够在不依赖 Quantity 的情况下完成 bulge 成弧、包括周期 NURBS 在内的子区间保守界、矩阵病态诊断及周期契约验收；圆锥类、`FromAffineConic` 和对应校验重载留待 M2，不进入 M1 导出集合。不得把仿射圆锥曲线、深度裁剪或 G-08 写入 M1 的能力声明。

### M2

在 M1 已完成的 G-07 上实现 `SCAffineConic3d`、G-06b、`FromAffineConic`、G-03b、G-05 和 `SCTransformedCurve3d`，对应声明、定义、导出和能力验收同步交付。M2 不再依赖尚未实现的 M3 入口，周期裁剪、周期源视图及嵌套视图在本阶段完成闭环。M2 完成后，必须保持任意源参数域，G-02 接受有限可逆的病态变换，G-05 在连续性支持范围内输出精确可见集，或带显式不确定范围的已证明近似结果；已证明可见区间及孤立点按第 11.3 节的质量门槛供 G-08 使用；G-08 允许有限奇异前向变换，并将镜像、剪切、非等比缩放和该类前向变换后的曲线直接交给现有投影入口。包装线和单点的解析证据必须保留，通用搜索未经证明的最优性继续标为 `optimality=Unknown` 并携带 `NoProof`，不得据此移除正式最近点缺口。

### M3

基于 M1 已发布的 G-07 和 M2 的曲线类型实现 G-04 采样，不再新增或更换周期求值语义。M3 验收采样与包围盒、深度裁剪、变换视图共用既有规范化入口；预算耗尽、细分深度耗尽和周期契约失败必须可观察，`repeatPeriodicStart` 必须遵守样本预算。

### M4

完成跨能力验收、Quantity 接入和缺口标记迁移。只有 G-05 的区间完整性、孤立点、边界误差与质量门槛，以及 G-08 的参数保持、投影分派和正式最近点消费门槛均通过后，Quantity 才能移除相应已证明子集的可见片段近似或缺失标记；带边界不确定范围的近似裁剪、不连续 NURBS 裁剪及未证明全局最优的投影仍保留对应缺口。

每个里程碑的提交门槛：

- 公开头、实现、公共头清单、内部头清单、CMake 源文件清单和测试清单同步提交；
- 至少一个正常路径、一个大尺度路径、一个退化路径和一个非有限输入路径；
- 状态、payload 有效性、失败原因、质量字段和证据字段均有断言；
- 通过公开头独立编译、Windows 共享库包消费者的实际成员调用链接及对应能力测试；
- 至少一个跨能力闭环测试：M1 覆盖 G-06a、G-07 与 G-03a，M2 覆盖 G-02/G-06b/G-03b、G-05、G-08 及周期源求值，M3 覆盖 G-04 与既有 G-07/包围盒/裁剪/视图的一致性，M4 覆盖最终结果接入与 Quantity 迁移；
- 固定样本、区间、错误位置和能力声明的确定性顺序；
- 在 Geometry 文档中记录已支持子集和仍保留的边界；
- 验收完成前，Quantity 保留原始几何及缺口标记，不提前宣称能力已补齐。

## 14. Quantity 迁移对照

| Quantity 当前责任 | 补全后的 SCGeometry 入口 | 迁移要求 |
|---|---|---|
| bulge 解析和圆心/半径计算 | `BulgeToArc` | 删除 Quantity 内部公式，保留源字段和失败诊断映射 |
| 三维圆/椭圆变换 | `SCAffineConic3d`、`TransformAffineConicWithStatus` | 使用同一参数基和区间，禁止把变换后圆继续标记为 `Circle`；有限可逆病态变换仍按 G-02 处理 |
| 可见片段包围盒 | `BoundsWithStatus` | 检查覆盖质量、`maxError` 有效位和 evidence |
| NURBS/圆锥采样 | `SampleCurve` | 读取参数值和误差证明，预算耗尽时保留近似状态；按选项处理周期首点 |
| 近远深度范围内的可见曲线 | `ClipCurveToDepthRangeWithStatus`、`TransformCurveParameterRangeWithStatus` | 正式捕捉只消费 `Exact` 且无不确定带的完整可见集；`VerifiedApproximation` 的已证明可见区间仅作近似预览，保留不确定带及缺口；位置跳变或连续性未证明时保留缺口，不在 Quantity 拼接区间或复制算法 |
| CAD 几何诊断 | `ValidateCadGeometry` | M1 接入已有类型及周期校验，M2 再接入圆锥校验；按版本和类型支持范围调用，使用枚举和索引生成中文诊断，不解析 Geometry 内部字符串 |
| 周期 NURBS 参数 | `NormalizeParameter` | 所有 CAD 求值、采样、包围盒和深度裁剪统一规范化；半开域内原值透传、精确终点映射起点，不按容差吸附；现有直接求值保持兼容 |
| 动态观变换曲线 | `TransformCurveParameterRangeWithStatus` | 不在 Quantity 创建适配器或最近点算法，允许有限奇异前向变换并复用 `ProjectPointToCurveWithStatus`；投影只接收 `tolerance.geometry`，正式捕捉同时满足精确裁剪及 `hit/optimality=Verified` 等第 11.3 节全部条件，未证明时保留缺口 |

Geometry 发布后，Quantity 必须在 `03-几何展开与二维查询.md` 中按 `SCCadGeometryCapabilities.algorithmVersion` 和能力字段引用正式接口；只有对应能力字段打开、能力测试通过、状态契约已发布且具体结果满足对应证明门槛时，才能移除该已支持子集的缺口标记。

## 15. 当前实施状态

本轮已在 Geometry 中落地 G-01 bulge 转弧、G-03 线/圆弧/NURBS/仿射圆锥参数区间包围盒、G-04 线/圆弧/仿射圆锥/有理 NURBS 采样、G-07 周期参数规范化和结构契约校验，并新增 `SCCadCurve3d`、`SCAffineConic3d`、`SCTransformedCurve3d` 及相关状态接口。NURBS Bézier 提取、限制和采样细分使用随次数、最小归一化权重及细分深度增长的舍入余量；运算量或误差预算不能保持有限时不宣称覆盖/采样误差已证明。G-05 当前对线、圆弧、仿射圆锥曲线和连续的一次有理 NURBS 执行深度事件裁剪；对任意次数 NURBS 的 `degree+1` 重 knot 已检查左右 Bézier 极限及 knot 实际点值，确认跳变返回 `UnsupportedCurve`、数值无法证明连续时返回 `NoProof`。高次 NURBS 另可在每个 knot span 的保守盒都证明全可见或全不可见时给出完整 `Exact` 结论；区间投影逐步向外舍入，算术溢出时返回 `Unknown + Unrepresentable`。根隔离迭代数和节点数现按单次调用累计计费，精确判别式相切根的参数区间二分收紧也计入迭代预算；预算耗尽时返回 `Unknown + SearchIncomplete + NoProof` 且清空部分 payload；高次 NURBS 现在按 knot span 构造向外包围的有理深度 Bernstein 系数，并将简单变号根隔离接入裁剪结果：Bernstein 符号变化数与端点异号共同证明单根存在及唯一性，向外舍入的参数带经保守曲线盒验证参数误差和空间直径；根带之间用连续性及无根证明配合中点区间符号确定可见侧，只输出带外已证明可见区间；根隔离预算按整次调用跨 span 和近远平面累计；回归测试还覆盖容差大于根间距时不合并两个深度事件，以及 `z(t)=t²`、裁剪平面 `z=2` 时将 `√2` 的不确定根带作为 `VerifiedApproximation` 返回，不能误报 `NoResult`。任一根无法隔离、根带无法满足双重误差或预算耗尽时返回 `Unknown` 且清空 payload。次数不超过 44 的 NURBS span 若其 knot 提取插值比可精确表示为二进制浮点且扩展算术无损，可精确构造齐次深度 Bernstein 系数；随后通过 Bernstein 到幂基的整数因子转换及无除法伪余式求 gcd(P,P')，构造平方自由多项式后将一般重复根（包含非 clamped、多 span 内部及源端点事件）按单根隔离；伪余式消元和根区间隔离共用调用级迭代预算。提取比不可精确表示或扩展算术失败时，简单根仍走区间隔离，重复根继续 fail closed；次数超过 44 的一般非 dyadic 重复/相切根仍未实现；单 span clamped 四次有理 Bézier 深度分子若精确化为 `(a t²-c)²` 且唯一非负根位于 `[0,1]`，现可用整数因子精确检验幂基结构，再以精确展开对 `a t⁴-c` 作预算内二分并交由参数/空间双误差验证；超出源域的根不产生边界，预算不足 fail closed。未满足可直接对应原始控制点条件的高次内部 knot 根仍未实现；高次非 clamped 源端点根已增加受限支持：仅当 span 深度 Bernstein 系数可经无损精确构造且根映射可精确表示时返回 `Exact`，其它情形仍 fail closed；单 span clamped 高次 NURBS 的齐次深度 Bernstein 系数若经精确三阶有限差分证明实际次数不超过二次，则通过精确判别式识别其任意位置的二重根；可精确表示的根返回孤立精确事件，不可精确表示的根生成向外包围的参数带并接受参数及空间双误差验证，否则 fail closed。对于单 span、clamped 的有理 Bézier NURBS，现可将精确扩展算术构造的齐次深度 Bernstein 系数随 dyadic 二分传播；当重复根恰落在可表示的二分节点、节点两侧符号变化数证明不存在其它未隔离根时，可证明归一化参数中的精确根；当前仅当源参数映射也保持精确（如测试覆盖的 `[0,1]` 单 span）时作为 `Exact` 孤立点返回，其它源参数域经向外映射后按已验证误差带处理，符号或细分证明失败则继续 fail closed。混合共面与非共面 span 时，若某 span 的全部活动控制点经精确扩展算术证明位于同一裁剪面，则会加入共面起止事件，并在 gap 可见性判定中直接认证该 span；前置保守盒无法构造时继续进入根隔离流程，不提前拒绝；内部 knot 重数为 `degree` 或 `degree+1`、连续性已证明且对应原始端点控制点深度精确落在裁剪面时，根隔离会把相邻 Bernstein span 的端点系数置为精确零，并将同一精确根合并；一次 NURBS 的非 clamped 源端点根由首末相交 span 精确求解，并与 `SourceStart`/`SourceEnd` 来源合并；当近远平面重合且保留区间内每个相交 span 的活动控制点都经精确扩展算术证明位于该平面时，高次 NURBS 可直接返回完整精确共面区间；一次 NURBS 的内部 knot 根由相邻线性 span 求解后按精确参数合并，并保留单点可见集；受限二次 Bézier 子集（次数为 2、三权重为正有限值、clamped 源域 `[0,1]`、深度方向为轴向单位向量；对有理曲线按齐次深度分子证明）可用精确扩展算术证明二重根，并将可表示根作为 `Exact` 孤立点、不可表示根作为向外包围的 `VerifiedApproximation` 不确定带；单 span clamped 高次曲线还支持落在 dyadic 二分节点上的其它可证明重复根；归一化根映射到非 `[0,1]` 源参数域时仍须通过向外参数带和空间误差验证，不提升为精确源参数点；其它不满足此前提的切触根仍 fail closed。对 clamped NURBS 源端点，若精确扩展算术证明端点深度恰等于裁剪面，则合并 `SourceStart`/`SourceEnd` 与平面来源，并保留为精确孤立点；高次裁剪允许 `parameterEpsilon=0`，仅当根及其到源参数域的映射均经精确证明时输出零误差 `Exact` 事件，否则 fail closed。G-06 的点/向量首个非有限坐标位置、变换矩阵与平移坐标位置、NURBS 首错类型/位置及 knot 重数上限、仿射圆锥的退化扫掠分类、3×3 矩阵精确行列式符号判定及保守条件数上下界分类已实现；秩判定先识别零行/列和相同行/列，再按行二次幂可逆缩放并用浮点展开精确判定行列式符号；展开遇到下溢或不可表示时返回 `Unknown + NoProof`，不使用未认证的近似主元结论。矩阵校验直接使用该可证明秩判定，再用行列式下界/Frobenius 上界证明良态、候选向量残差上界证明病态；本轮为一般矩阵增加近似逆证书：逆矩阵候选只用于构造，向外舍入界须先证明 `||I-BA||F < 1`，再以 `(1-r)/(||A||F·||B||F)` 作为 `sigmaMin/sigmaMax` 下界，严格高于相对阈值才判良态；对角/置换对角矩阵按尾数和指数精确比较阈值，对经浮点展开精确证明行或列两两正交的一般矩阵则按每行/列分别进行可逆二次幂缩放，比较范数平方、尺度指数差与阈值平方的精确展开，从而在全矩阵统一缩放会下溢的跨尺度情形下仍按实际奇异值比例完成分类；证据不足时返回 `Unknown + NoProof`。矩阵分类不承诺完备判定；证据不能区分阈值两侧时按合同返回 `Unknown + NoProof`。点、向量、变换、二维/三维圆弧、仿射圆锥、NURBS 及周期契约的公开校验重载均已实现并纳入能力声明，`cadValidation` 已开启。G-09 当前提供曲线—曲线状态求交；G-08 当前对变换线（包括可组合的嵌套视图）提供屏幕距离解析投影；对单层或嵌套变换下非周期、位置连续的一次有理 NURBS 逐个 knot span 在变换后逻辑空间解析投影到线段，并反解有理参数、比较所有保留 span 的候选后证明全局最优；遇到跨越不连续满重 knot 的范围时不提升通用搜索证据；对变换链中含精确零线性矩阵的常量视图，以及单层变换精确消去仿射圆锥两个轴向量的常量视图，提供最小保留参数单点解析投影；将 `SCArcSegment3d` 包装为等价仿射圆锥后，对线性变换精确证明仍为圆的圆弧提供解析投影；对合成后的单层或嵌套变换中由浮点展开精确证明两个轴向量仍等长且正交的仿射圆锥，提供保留参数区间上的圆解析投影并验证全局最优性。其它通用源曲线仍无全局最优性证明；`transformedCurveView` 能力位已开启，只代表视图和投影分派可用，结果仍须检查各自的 `hit`、`optimality` 和失败原因证据。G-05 的 `curveDepthClipping` 能力位已开启，表示深度裁剪状态与质量合同及已证明支持子集已发布；无法证明连续性、根完整性或误差门槛的有效输入仍返回 `Unknown` 且不暴露 payload。Quantity 的导入规范已记录 Geometry 当前能力位和消费门槛，运行时代码迁移及 M4 跨能力验收尚未完成。
本轮审查修复了 G-08 嵌套变换投影的最优性误证：逐层浮点变换可能与合成变换舍入不同，因此只有实际候选与查询点距离精确为零时才证明全局最优；其余结果保留已验证命中并将最优性标为 `Unknown`。G-05 的一般平方自由伪余式消元和精确系数提取上限均扩展到 44；Bernstein 到幂基转换所需的整数因子通过 26 位二进制分块保持精确，乘积在 `uint64_t` 溢出前受检，超过上限会在进入该路径前拒绝。17～44 次二次切触及一般三次重复根均增加回归，其中 24～44 次覆盖非 dyadic 双根 `t=1/3`，并验证空间误差带；高次控制点先约去公因子，再按二次幂缩放以保持根的精确性并使端点求值误差落入空间误差预算。度 45 回归验证返回 `Unknown + NoProof` 且不暴露部分 payload。超过 44 次的一般重复根仍未实现，伪余式扩展不可精确表示或误差带无法满足时继续 fail closed。
G-05 另外增加 17 次非 dyadic 三次重复根 `t=1/3` 的双误差回归：空间容差 `1e-3` 时给出已验证不确定带，收紧至 `1e-4` 时返回 `Unknown + NoProof` 且不暴露部分 payload。
G-05 的高次升阶二次切触间隙分类现优先使用精确系数进行扩展算术 De Casteljau 判号；只有精确扩展证明局部参数候选映射回实际间隙采样点时才采纳该符号，否则沿用向外区间判定并 fail closed。此修复避免高次区间包络跨零造成无必要的 `NoProof`，同时不在近似采样参数上声称精确分类。
能力声明已按 M1～M4 的已交付支持集合升级至 `algorithmVersion=4`；`cadValidation` 和 `affineConicTransform` 随已完成的校验重载及仿射圆锥变换开启，`transformedCurveView` 已开启，表示变换视图可进入既有投影分派；通用搜索只返回已验证命中时必须携带 `optimality=Unknown + NoProof`，该能力位不声明全局最近点已证明。`curveDepthClipping` 已开启，遵守第 8.1 节状态与质量合同；超过精确消元次数上限或无法证明连续性、根完整性及误差门槛时按合同 fail closed。
G-08/G-03 继续审查发现变换视图的区间包围盒曾忽略调用者请求的子区间，并在部分角点变换溢出时可能留下不完整盒。本轮改为逐层将请求区间传至源曲线包围盒，只要任一角点或外扩不可表示即返回 `Unknown + Unrepresentable`、不暴露 payload；回归覆盖嵌套视图子区间范围及角点溢出。变换视图工厂和状态求值现区分非有限输入、非法参数域、非法容差，并保留嵌套视图的求值失败原因；相关回归验证 `Unknown + Unrepresentable` 的传播。
G-02 按第 5.3 节补充了高相位回归：使用 100 位十进制预计算常量验证 `startAngle=2^60`、单位扫掠下的起点、中点、终点、端点距离以及一、二阶导数，并验证大起始相位下的负向多圈扫掠；没有新增运行时依赖。

为保持模块依赖，CAD 共享状态类型实际放在 `Include/Types/SCGeometryEvidence.h` 和 `Include/Types/Geometry3d/CadGeometryTypes3d.h`，`Core` 头文件通过薄转发层公开；这与本方案中共享类型直接位于 `Include/Core` 的文件布局不同，接口语义不变。

用户明确授权使用 `GenerateGeometryVS2022.bat` 生成 VS2022 工程并编译、运行单元测试，本轮已按此授权执行。最终全量 CTest 共 1237 项，其中 1221 项启用测试全部通过、16 项预置 Gap 测试禁用，包含 CAD 几何坐标首错位置、高尺度矩阵分类、有理二次 Bézier 切触根、高次 clamped Bézier dyadic 节点重复根、多 span 四次 NURBS 重根、高次非 clamped 源端点根、一般四次有理 Bézier 重根、四重根、偶平方特例及迭代预算/域外排除回归、三次升阶二次切触根、高次 NURBS 精确共面段和连续性、二次 NURBS C0/满重数内部 knot 根、13 次、16 次二次切触及 17～44 次一般三次重复根、18～44 次升阶二次切触、24～44 次非 dyadic 三次重复根双误差验收及 45 次上限 fail closed 验收、clamped 与非 clamped 一次 NURBS 源端点事件、变换圆锥常量与等轴正交圆解析投影、变换一次 NURBS 全局线段投影、嵌套变换下的舍入/距离平方下溢证据回归、变换视图范围包围盒、溢出 fail-closed 与状态原因传播、仿射圆锥和周期 NURBS 跨能力组合及一般正交行/列矩阵和一般剪切近似逆证书分类；包消费者和模块依赖检查通过。Geometry 侧按已证明的能力子集发布：G-05 的一般重复根超过 44 次或精确消元/空间误差证明失败时返回 `Unknown + NoProof` 且不暴露 payload；G-08 对没有全局最优性证明的通用源曲线保留 `optimality=Unknown + NoProof`，不把该结果作为正式最近点。 `transformedCurveView` 已开启，但通用投影的全局最优性仍必须按结果证据判断。Quantity 运行时代码迁移与 M4 验收属于 Quantity 侧，本轮按用户限定范围未修改。
