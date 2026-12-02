# SCGeometry 能力差距补全实施文档

## 1. 文档目的

本文依据 `D:\code\StableCore\Quantity\Docs\Design\Geometry\SCGeometry能力差距需求.md` 编写，用于指导 SCGeometry 补齐 CAD 导入和动态观三维捕捉所需的 G-01～G-08 能力。

本文是实施方案，不是完成验收记录。实现阶段必须同时提交公开头文件、实现、能力声明和能力测试；Quantity 只接入正式接口，不在自身模块复制几何算法。

目标版本按能力依赖拆分为四个里程碑。G-03 拆成两个交付子集，避免仿射圆锥曲线尚未实现时提前声明完整包围盒能力：

| 里程碑 | 能力 | 交付目标 |
|---|---|---|
| M1 | G-01、G-03a、G-06 | bulge 精确成弧；线、圆弧、NURBS 参数区间包围盒；统一 CAD 几何质量校验 |
| M2 | G-02、G-03b、G-05、G-08 | 三维仿射圆锥曲线；仿射圆锥曲线包围盒；三维深度区间裁剪；保参数域变换曲线视图 |
| M3 | G-04、G-07 | 误差受控采样；NURBS 周期参数契约 |
| M4 | 跨能力验收与 Quantity 迁移 | 完成 G-05/G-08 结果接入、跨能力验收和缺口标记迁移 |

能力声明必须按上述子集发布。M1 不能把尚未包含仿射圆锥曲线的 G-03a 声明为完整 G-03。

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

`SCGeometryEvidenceStatus.reasons` 使用位掩码。成功且没有附加原因时必须为 `None`；未知、未证明近似和预算耗尽必须携带对应原因。`payloadValid=true` 只表示 payload 的字段可读取，不表示结果已经完整、唯一或最优。

新增统一质量枚举：

```text
enum class SCGeometryResultQuality {
    Exact,
    Conservative,
    VerifiedApproximation,
    UnverifiedApproximation
}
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
};
```

`geometry.distanceEpsilon` 使用长度单位，`geometry.angleEpsilon` 使用弧度，`geometry.parameterEpsilon` 使用对象参数单位，`geometry.boxPadding` 使用长度单位；`unitLengthEpsilon` 是无量纲长度偏差，`relativeSingularValueEpsilon` 是无量纲相对阈值，`maxSubdivisionDepth` 是整数预算。所有字段必须有限且非负；相对奇异值阈值必须为有限正数，细分深度必须大于零。

单位向量检查采用 `abs(length - 1) <= unitLengthEpsilon`。通过检查后，内部计算可以使用归一化副本；不满足检查时返回 `InvalidNormal`，不能静默归一化任意输入。参数区间默认要求有限且 `min <= max`，零长度区间表示单点区间并由各操作定义其结果。

新增结果结构不使用公共模板，避免跨 DLL 的模板 ABI 和头文件依赖。每个公开结果按以下顺序显式声明：

```text
SCGeometryOperationState state;
bool payloadValid;
Payload payload;
SCGeometryEvidenceStatus evidence;
```

G-06 的校验结果也遵循此顺序；`payload.valid` 表示对象校验结论，`state=HasResult` 表示校验操作本身完成，`state=InvalidInput` 仅表示校验参数或对象句柄无法读取。

## 4. G-01：bulge 精确转弧

### 4.1 公共接口

新增 `Include/Core/CadGeometry.h`，提供以下完整公开声明：

```text
struct SCBulgeArcPayload3d {
    SCArcSegment3d arc{};       // 归一化路径参数 [0,1]
    SCVector3d axisU{};         // 弦方向单位基
    SCVector3d axisV{};         // unitNormal × axisU
    double startAngle{0.0};     // 相对于 axisU/axisV 的起始角
    SCIntervald parameterRange{0.0, 1.0};
};

struct SCBulgeArcPayload2d {
    SCArcSegment2d arc{};
};

struct SCBulgeArcResult3d {
    SCGeometryOperationState state{SCGeometryOperationState::InvalidInput};
    bool payloadValid{false};
    SCBulgeArcPayload3d payload{};
    SCGeometryEvidenceStatus evidence{};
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

输入检查顺序固定为：

1. 两个端点、法向量和 bulge 有限；
2. 法向量长度在 `unitLengthEpsilon` 内接近 1，否则返回 `InvalidInput + InvalidNormal`；
3. 弦长大于 `geometry.distanceEpsilon`；
4. bulge 不为零；零 bulge 由调用方按直线处理，不返回退化圆弧；
5. 半径、中心、扫掠角和局部基有限；
6. 起点和终点回代误差不超过距离容差，且正式圆弧有效。

便捷 2D 入口使用相同的公式和失败优先级。所有结果的 `evidence.region` 和 `evidence.hit` 在成功时标为 `Verified`，失败时保留对应原因。

### 4.3 文件与测试

- 新增：`Include/Core/CadGeometry.h`、`Source/Core/CadGeometry.cpp`；
- 复用：`Types/Geometry3d/SCArcSegment3d.h`、`Core/ArcOps3d.h` 的圆弧数据语义；
- 新增测试：`UnitTests/Capabilities/Core/TestCadGeometryBulge.cpp`。

测试至少覆盖 `bulge=1/-1` 半圆方向、正负小弧和大弧、零弦长、零 bulge、非单位法向、非有限值、可表示性失败、极大有限 bulge、端点回代误差和 2D 便捷入口。测试同时断言结果字段顺序契约和失败时 `payloadValid=false`。

## 5. G-02：三维仿射圆锥曲线

### 5.1 参数曲线类型

新增 `Geometry3d/SCAffineConic3d`，实现 `ISCCurve3d`。类型只描述三维圆、椭圆及其仿射像，统一采用以下参数语义：

```text
P(t) = center
     + axisU * cos(theta(t))
     + axisV * sin(theta(t))

theta(t) = startAngle + sweepAngle
         * (t - parameterRange.min) / (parameterRange.max - parameterRange.min)
```

当参数区间是零长度区间时，`theta(t)=startAngle`，曲线视图退化为单点；零长度区间不用于声明完整圆弧。`axisU` 和 `axisV` 是半轴参数基，不要求变换后正交，但必须有限、非零且线性无关。`parameterRange` 是调用者提供的原始参数区间，允许 `sweepAngle` 为负值；参数区间自身仍保持 `min <= max`。

类型至少提供：

- `PointAt(t)`；
- `TangentAt(t)`，返回按原参数 `t` 求导的一阶参数导数，不自动单位化；
- `Evaluate(t, derivativeOrder)`，支持 0～2 阶并按参数区间跨度计算导数；
- `ParameterRange()`、`Bounds()`、`IsValid()`、`Clone()`；
- `TransformAffineConicWithStatus(conic, transform)`，使用 `SCTransform3d` 和同一参数域。

`PointAt/Evaluate/TangentAt` 对有限域外参数不自动夹取；调用方只能把 `ParameterRange()` 内的参数作为该曲线片段的有效输入，域外调用返回无效求值。`TangentAt(t)` 与 `Evaluate(t, 1)` 的一阶导数必须使用同一参数跨度和同一有限性规则。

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

输入必须是有效圆锥曲线和有限仿射变换。G-02 要求接受任意有限可逆仿射矩阵，包括相对病态但仍可逆的线性部分；`relativeSingularValueEpsilon` 只用于记录奇异性诊断或证据，不得把所有病态可逆矩阵拒绝为 `IllConditionedTransform`。线性部分确认奇异时返回 `InvalidInput + SingularTransform`。若输入或输出非有限、轴基变换后无法保持线性无关、或结果不可表示，则返回 `Unknown + Unrepresentable`，且 `payloadValid=false`。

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

测试覆盖恒等变换、旋转、镜像、剪切、X2/Y1 非等比缩放、任意源参数区间、负扫掠、参数区间保持、起点保持、`TangentAt` 和 0～2 阶导数线性变换、退化轴、奇异变换、有限病态可逆变换和大坐标有限性。测试必须确认有限病态可逆矩阵能够产生结果，确认奇异矩阵被拒绝，并断言失败时 `payloadValid=false`。

## 6. G-03：参数区间保守包围盒

### 6.1 状态接口

新增公共 `Geometry3d/SCCadCurve3d`，作为 CAD 曲线的统一拥有型输入并实现现有 `ISCCurve3d`。它内部复制或拥有正式几何数据，并提供以下工厂：

```text
class SCCadCurve3d final : public ISCCurve3d {
public:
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

`SCCadCurve3d` 的工厂失败时返回 `IsValid()==false` 的对象，不抛出异常；所有状态入口把该对象视为 `InvalidInput`。`SCArcSegment3d` 作为现有几何数据结构，统一按原生 `[0,1]` 参数解释；当工厂传入其它 `parameterRange` 时，包装器保留该源参数区间并把求值参数映射到圆弧原生 `[0,1]`。线、圆弧、仿射圆锥曲线和 NURBS 的所有公开求值、包围盒和克隆行为都经过该包装器统一表达。

在 `Core/Measure.h` 增加状态入口，保留现有整曲线 `Bounds()`：

```text
struct SCGeometryCurveBoundsPayload3d {
    SCBox3d box{};
    SCIntervald parameterRange{};
    SCGeometryResultQuality quality{SCGeometryResultQuality::Exact};
    double maxError{0.0};
    bool maxErrorValid{false};
    bool errorProven{false};
};

struct SCGeometryCurveBoundsResult3d {
    SCGeometryOperationState state{SCGeometryOperationState::InvalidInput};
    bool payloadValid{false};
    SCGeometryCurveBoundsPayload3d payload{};
    SCGeometryEvidenceStatus evidence{};
};

[[nodiscard]] GEOMETRY_API SCGeometryCurveBoundsResult3d BoundsWithStatus(
    const SCCadCurve3d& curve, const SCIntervald& parameterRange,
    const SCCadGeometryTolerance& tolerance = {});
```

`parameterRange` 必须有限、`min <= max`，且包含于包装器的有效参数域；不得自动夹取调用者区间。零长度区间返回求值点的退化盒。`payload.parameterRange` 必须逐值保留调用者区间。

`Conservative` 表示盒已证明覆盖指定区间的真实曲线，必须设置 `maxError=0`、`maxErrorValid=true`、`errorProven=true`。`VerifiedApproximation` 只有在同时给出覆盖证明和外扩误差上界时才能使用，并将 `maxErrorValid` 和 `errorProven` 都设置为 `true`；`UnverifiedApproximation` 不得作为空间索引或裁剪的保守界，通常返回 `state=Unknown`。`maxError` 定义为“真实曲线可能落在返回盒外的最大距离上界”，只表达覆盖误差，不表达返回盒相对精确盒的外扩量；已证明覆盖时必须为 `0`。当覆盖误差不能证明时，`maxErrorValid=false`，调用方不得读取 `maxError`。

### 6.2 分类型实现

- 线曲线：计算区间端点，按每个坐标的线性单调性得到精确界。
- 圆弧和 `SCAffineConic3d`：检查参数区间端点及各坐标导数为零的极值参数；角度范围按 `startAngle`、`sweepAngle` 和参数区间映射处理，不能只检查固定采样点。
- NURBS：按有效 knot span 分片，将输入区间边界插入 Bézier 控制多边形。分片过程必须保留齐次控制点和正权重；对每个有理 Bézier 片段取欧氏控制点凸包的轴对齐盒，合并后得到 `Conservative` 结果。禁止只遍历整曲线控制点后声称其为子区间精确界。
- M1 的 G-03a 支持线、圆弧和 NURBS；M2 的 G-03b 增加仿射圆锥曲线。周期 NURBS 在 G-07 完成前不进入“已证明周期区间”能力声明。
- 不支持或工厂无效的曲线返回 `InvalidInput + UnsupportedCurve` 或 `Unknown + NoProof`，不以固定采样生成保守结果。

数值核复用 `Source/Detail/CadCurveNumerics.h`，并和 G-04、G-05、G-08 共用区间校验、稳定插值、有限性和 knot span 处理。span 合并按原参数升序和源 span 索引排序，结果盒合并顺序固定。G-08 对任意 `ISCCurve3d` 的内部包围盒需求必须复用同一证明内核，不能为变换视图另写未经证明的采样包围盒。

### 6.3 测试

新增 `UnitTests/Capabilities/Geometry3d/TestCurveBoundsSampling3d.cpp`，覆盖线、圆弧、仿射圆锥曲线、NURBS 子区间、大坐标、重 knot、非法参数域、零长度区间、不可证明曲线和 `maxError` 语义。测试必须验证真实曲线点全部落入 `Conservative` 盒，而不是只比较采样点；还要验证 `SCCadCurve3d` 各工厂的参数域、克隆所有权、无效对象状态和圆弧非 `[0,1]` 源参数区间。

## 7. G-04：误差受控采样

### 7.1 结果和误差定义

统一三维曲线采样接口使用 `SCCadCurve3d`，使线、圆弧、仿射圆锥曲线和 NURBS 具有同一参数及所有权语义：

```text
struct SCCurveSample3d {
    double parameter{0.0};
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

`maxPhysicalError` 必须有限且非负；`maxPhysicalError==0` 只对解析线段或其它可证明直线结果返回精确成功，非线性曲线无法满足时返回 `Unknown`。`maxSamples` 包含首尾样本，必须至少为 2；达到上限时不得追加超预算样本。`payload.parameterRange` 保留原区间，样本参数严格递增；零长度区间返回一个样本并把 `maxSamples` 要求解释为至少 1 的特例。

`repeatPeriodicStart=true` 只对完整周期或调用方明确要求闭合首尾的周期采样生效；重复的规范起点作为最后一个样本，计入 `maxSamples`，预算不足时返回 `Unknown` 并记录 `SampleBudgetExceeded`。未设置该选项时，一个完整周期只保留一个规范端点。其它曲线不得因该选项隐式追加样本。

误差指标是“曲线到端点折线的最大弦偏差上界”，不是对称 Hausdorff 距离。`achievedError` 只有在 `achievedErrorValid=true` 时可读；`errorProven=false` 时不能把该字段解释为已达到的误差。曲线到弦段的上界必须由解析公式或有理 Bézier 控制点凸包证明。

### 7.2 细分策略

- 线曲线直接返回端点；
- 圆弧根据半径、扫掠角和弦偏差公式计算初始分段，再按实际参数区间校验；
- 仿射圆锥曲线使用参数导数和有理 Bézier/凸包上界递归细分；
- NURBS 逐有效 knot span 转为有理 Bézier 区间，使用控制多边形到端点弦的距离上界；
- 每次细分前检查 `maxSamples` 和 `maxSubdivisionDepth`，预算耗尽分别记录 `SampleBudgetExceeded` 或 `SubdivisionDepthExceeded`；
- 样本去重按参数和位置的确定性规则执行，保留参数值，不从样本序号反推参数；
- G-07 完成后，周期 NURBS 先通过 `NormalizeParameter` 取得规范参数，再按同一规则处理接缝和跨周期区间；首点是否重复只由 `SCCurveSamplingOptions::repeatPeriodicStart` 决定。

输入无效时 `payloadValid=false`。样本存在但误差无法证明时 `payloadValid=true`、`state=Unknown`、`quality=UnverifiedApproximation`，`evidence.reasons` 至少包含 `NoProof`、`SampleBudgetExceeded` 或 `SubdivisionDepthExceeded` 之一。

### 7.3 测试

新增 `UnitTests/Capabilities/Geometry3d/TestCurveSampling3d.cpp`，覆盖误差预算、端点计数、样本上限、零长度区间、零误差、圆弧极值、仿射剪切、NURBS 重 knot、有理权重、参数值输出、细分深度耗尽、达到预算但无法证明误差、周期接缝、`repeatPeriodicStart` 计数以及所有输入非有限场景。测试必须验证选项缺省时不重复首点，启用选项且预算充足时只增加一个规范首点。

## 8. G-05：三维深度区间裁剪

### 8.1 输入输出

G-05 直接处理三维曲线与深度方向，不引入二维裁剪区域模型。公开入口使用 `SCCadCurve3d`，支持线、`SCArcSegment3d` 包装器、`SCAffineConic3d` 和 NURBS：

```text
enum class SCCurveDepthBoundarySource : std::uint8_t {
    SourceStart,
    SourceEnd,
    NearDepth,
    FarDepth,
    CoPlanarStart,
    CoPlanarEnd
};

struct SCCurveDepthClipBoundary3d {
    double parameter{0.0};
    SCCurveDepthBoundarySource source{SCCurveDepthBoundarySource::SourceStart};
    double errorBound{0.0};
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

深度函数固定为 `depth(t) = Dot(sourceCurve.PointAt(t) - depthOrigin, unitDepthDirection)`。输入曲线、深度原点、单位深度方向、近远裁剪值和容差必须有限且有效，`nearDepthMm <= farDepthMm`；单位方向的偏差按 CAD 容差校验，不能由接口隐式改写。`visibleIntervals[i].parameterRange` 是源曲线原参数域中的闭区间，按参数升序返回、互不重叠；相邻且间隔不超过容差的区间合并，同时保留零长度可见区间。

`boundaries` 是本结果内的唯一边界索引域，`startBoundaryIndex/endBoundaryIndex` 只能引用该数组的有效下标。每个边界必须标明来源、参数误差上界和是否已验证；`NearDepth`、`FarDepth` 表示深度平面事件，`SourceStart`、`SourceEnd` 表示源参数端点，`CoPlanarStart`、`CoPlanarEnd` 表示连续共面可见段的端点。边界数组按参数、来源枚举值和候选事件顺序稳定排序，重复事件按参数容差合并但不得丢失来源证据。

完整结果的状态规则如下：

- `HasResult`：裁剪完成、`payloadValid=true`，所有可见区间和边界证据完整，`evidence.negativeCompleteness=Verified`；
- `NoResult`：裁剪完成、`payloadValid=true`、`evidence.negativeCompleteness=Verified` 且没有可见区间；
- `Unknown`：存在未解决根、连续共面段无法转换、输入类型不支持、预算耗尽或证据不完整，`payloadValid=false`；即使已经找到孤立交点，也不得把不完整结果作为可消费的可见区间。

### 8.2 算法流程

1. 校验曲线、深度原点、单位深度方向、近远值和容差；检查曲线参数域有限、非降序并保留源参数语义。
2. 按曲线类型处理深度函数：线曲线使用线性区间求解，圆弧使用三角函数区间求解，`SCAffineConic3d` 使用其参数表达式和导数极值，NURBS 按 knot span 进行区间界和根隔离。所有候选根必须回代 `depth(t)` 和曲线点并通过容差验证。
3. `IntersectAllPlaneCurveWithStatus` 只能作为内部候选交点辅助函数；它不得成为 G-05 的公开输入或结果契约，也不能替代深度函数的完整性证明。
4. 加入源参数端点和近远深度事件，按参数升序稳定排序；相邻事件按 `parameterEpsilon` 去重，保留来源、误差界和验证状态。
5. 对相邻事件区间取内部测试参数，按深度闭区间 `[nearDepthMm, farDepthMm]` 判断可见性；对共面连续段保留连续区间及其 `CoPlanarStart/CoPlanarEnd` 证据，不把连续事件压缩为单点。
6. 合并相邻且可证明连续的可见区间，建立区间到边界数组的索引；校验区间闭合、排序、不重叠和所有索引有效后再输出结果。

G-05 的完整输出直接提供给 Quantity，Quantity 只消费已完成结果中的 `visibleIntervals` 和边界证据，然后把每个可见参数区间交给 G-08；G-05 不生成二维 fragment，也不复制投影、捕捉或最近点算法。

### 8.3 测试

新增 `UnitTests/Capabilities/Geometry3d/TestCurveDepthClipping3d.cpp`，覆盖线、圆弧、仿射圆锥曲线、NURBS、近远值相等、闭区间端点、共面连续段、源端点事件、近远深度平面事件、相切、多个可见区间、相邻区间合并、零长度区间、周期参数、非法单位方向、非有限输入、根隔离预算耗尽、未验证证据和 `IntersectAllPlaneCurveWithStatus` 仅作为内部辅助的接口边界。测试必须断言完整结果的区间闭合、排序、非重叠、边界索引有效、来源类型完整，以及不完整结果不会暴露为可消费 payload。

## 9. G-06：CAD 几何质量校验

### 9.1 公共校验结果

在 `Core/Validation.h` 增加 CAD 专用类型和显式入口，不复用无区分的 `Validate` 重载。先固定校验问题枚举，再定义位置和结果结构：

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

位置字段均为零基索引；只返回按对象遍历顺序发现的第一个错误，后续错误由专门的全量诊断入口另行扩展。

公开入口使用显式名称和完整类型：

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

校验操作完成但对象非法时返回 `state=HasResult`、`payloadValid=true`、`payload.valid=false`，并提供 issue/location/reasons；校验参数、句柄或容差无法读取时才返回 `InvalidInput`。

### 9.2 校验范围

必须覆盖：

- 点、向量、角度、半径、中心和参数的有限性；
- 单位向量、正交基、线性无关基和法向；
- `SCTransform3d` 的有限性、可逆性和相对病态；
- 零弦长、零半径、退化扫掠和退化参数区间；
- NURBS 控制点、权重数量、正有限权重、knot 有限性、非递减性和有效域；
- 参数区间、扫掠角、闭合性和周期契约。

矩阵病态判断不能复用 `SCMatrix3d::Inverse(eps)` 的绝对行列式阈值。实现不引入第三方线性代数依赖，采用固定流程的缩放 3×3 对称矩阵特征值算法：先按最大元素缩放矩阵，构造 `AᵀA`，使用固定排序和固定最大迭代次数的 Jacobi 对角化，得到 `sigmaMin` 和 `sigmaMax`；未收敛时返回 `Unknown + NoProof`，不能把未收敛结果分类为可逆。

使用：

```text
sigmaMin == 0                         -> SingularTransform
sigmaMin <= relativeEpsilon*sigmaMax -> IllConditionedTransform（仅诊断）
otherwise                              -> 可逆且未触发病态诊断
```

`SCMatrix3d::Inverse(eps)` 继续保持现有绝对容差语义。G-06 保留相对病态诊断；G-02 只因线性部分确认奇异而拒绝，有限且可逆的病态矩阵仍必须继续变换。G-08 的前向屏幕变换只使用有限性检查，详见第 11 节。

### 9.3 测试

新增 `UnitTests/Capabilities/Core/TestCadGeometryValidation.cpp`，覆盖有限性、非单位法向、非正交或共线基、病态矩阵、不可逆矩阵、零弦长、零半径、非法 knot、零/负/非有限 weight、非法参数区间、零长度区间、周期契约和位置索引。测试固定第一个错误和矩阵算法在尺度缩放前后的分类一致性。

## 10. G-07：NURBS 周期参数契约

### 10.1 参数规则

为 `SCNurbsCurve3d` 增加显式参数规范化和周期校验结果：

```text
struct SCNurbsParameterPayload {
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

有效参数域继续由 `knots[degree]` 到 `knots[controlPoints.size()]` 定义，周期长度为该区间长度。周期对象的 CAD 参数语义是规范半开域 `[start,end)`：有限域外参数按周期折返，`end` 规范化到 `start`，与端点的差值不超过 `parameterEpsilon` 时使用同一规范端点；先处理端点容差，再执行商余数折返，优先级固定。`SCIntervald` 仍只表示数值闭区间，半开语义只属于 `NormalizeParameter` 的规范化策略，不能据此改变 `ParameterRange()` 的类型或现有直接求值行为。跨多个周期的标量参数允许输入，但必须使用稳定的商余数计算；参数差或周期长度不可表示时返回 `Unknown + Unrepresentable`。`BoundsWithStatus`、`SampleCurve` 和 `ClipCurveToDepthRangeWithStatus` 只接受包含于 `ParameterRange()` 的单个数值区间，不把多周期区间隐式展开。

为保持当前 1.x 兼容性，已有 `PointAt/Evaluate` 的直接调用继续沿当前规则处理：有限域外参数夹到有效端点，非有限参数返回无效求值。G-03～G-05 以及新的 CAD 采样和捕捉适配器必须先调用 `NormalizeParameter`，再用规范参数调用 `PointAt/Evaluate`。因此周期折返是 CAD 参数契约，不会静默改变现有直接求值入口。

周期契约校验至少检查：有效域、有限正周期、周期声明与几何闭合点、首尾可用导数阶数的一致性、knot 和控制点的周期结构。`periodic=true` 但校验失败时，`NormalizeParameter` 返回 `InvalidInput + PeriodicContractInvalid`；`IsPeriodic()` 仍只表示构造声明，不等同于周期契约通过。

采样、参数区间包围盒和裁剪必须使用同一规范化入口。周期包围盒对一个完整周期只保留一次几何端点；周期裁剪结果中的参数按原输入参数顺序输出，但规范化后的同一周期端点按 `parameterEpsilon` 合并。

### 10.2 兼容边界

`IsPeriodic()` 的公开符号保留，并在 `SCNurbsCurve3d.h` 注释中明确其含义是“周期声明是否存在”。现有 `PointAt/Evaluate` 的夹取语义保持不变；新增 `NormalizeParameter` 是周期 CAD 运算的唯一入口。实现阶段必须同步更新 `docs/审查整改/H6NURBS接口说明.md`，说明周期对象的直接求值兼容语义和 CAD 规范参数语义，避免两份文档冲突。

### 10.3 测试

在现有 `UnitTests/Capabilities/Geometry3d/TestNurbsNumerics3d.cpp` 或新文件中增加：周期域折返、`start/end` 规范化、重 knot、闭合点、首尾导数、域外直接求值兼容行为、非法周期声明、大参数折返、跨多个周期、采样与包围盒使用相同规范化规则。

## 11. G-08：保参数域变换曲线视图

### 11.1 视图类型和唯一入口

新增 `Geometry3d/SCTransformedCurve3d`，内部持有源曲线的拥有型克隆、保留参数区间和 `SCTransform3d`。公开构造函数只接受正式曲线和已验证区间；Quantity 不创建自定义 `ISCCurve3d` 适配器。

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

结果 payload 使用 `std::shared_ptr<const ISCCurve3d>`，由工厂把源曲线的 `Clone()` 转为独立拥有对象；源对象生命周期不影响结果。`SCTransformedCurve3d::Clone()` 再复制源曲线、保留区间、变换和有效性语义。

### 11.2 输入和求值契约

以下任一条件失败时返回 `InvalidInput` 且 `payloadValid=false`：

- `sourceCurve.IsValid()` 失败；
- `retainedRange` 不是有限闭区间；
- `retainedRange` 不包含于 `sourceCurve.ParameterRange()`；周期源曲线必须先传入已规范化的区间；
- `worldToLogical` 或其线性部分包含非有限值；
- 源曲线克隆失败或克隆对象无效；
- 区间边界求值或变换后结果非有限。

G-08 是前向变换视图，`worldToLogical` **不要求可逆**。逻辑屏幕平面的正交投影可以使用秩二线性矩阵；G-06 的相对病态检查只用于需要求逆的操作和 G-02 的圆锥变换。不可逆但有限的前向变换成功时，证据中不得声称存在逆变换；非有限变换仍返回 `InvalidInput + NonFinite`。

成功视图必须满足以下数值恒等式：

```text
view.ParameterRange() == retainedRange
view.PointAt(t) == worldToLogical.Apply(sourceCurve.PointAt(t))
view.Evaluate(t,n).point == worldToLogical.Apply(sourceCurve.Evaluate(t,n).point)
view.Evaluate(t,n).firstDerivative == worldToLogical.Apply(sourceCurve.Evaluate(t,n).firstDerivative)
view.Evaluate(t,n).secondDerivative == worldToLogical.Apply(sourceCurve.Evaluate(t,n).secondDerivative)
```

等式按调用者距离容差逐分量比较；`n` 支持 0～2 阶。源曲线某次求值或线性变换后不可表示时，`EvaluateWithStatus` 返回 `Unknown + Unrepresentable`，其 `payloadValid=false`；为保持 `ISCCurve3d` 兼容，旧的 `Evaluate` 只返回无效 `SCCurveEval3d`，不能返回默认原点。构造成功不等于所有参数处的数值都已预证明有限。

`BoundsWithStatus()` 必须覆盖保留区间内的实际变换曲线：优先调用 G-03 的参数区间保守界，再对返回盒的八个角点应用 `worldToLogical`，并检查角点变换是否有限。零长度保留区间返回点盒。旧的 `Bounds()` 只在状态为 `HasResult` 时返回有效盒；无法证明覆盖时返回无效盒，不能把未知结果伪装成保守界。`ParameterRange()` 必须逐值等于 `retainedRange`，不得重映射到 `[0,1]`。

结果状态使用 `SCGeometryOperationState`、`payloadValid` 和 `SCGeometryEvidenceStatus`。只有 `payloadValid=true` 且状态为 `HasResult` 或带有可读取 payload 的 `Unknown` 时，Quantity 才能把 `*payload.curve` 传给 `ProjectPointToCurveWithStatus`；投影调用方仍需检查自己的结果证据。

### 11.3 Quantity 接入边界

Quantity 只负责：

1. 调用 `ClipCurveToDepthRangeWithStatus`，提供相机深度原点、单位深度方向、近远深度和 CAD 容差；只消费 `HasResult` 的完整可见区间和边界证据，`NoResult` 直接结束该曲线，`Unknown` 保留缺口状态；
2. 对每个完整可见参数区间构造 `worldToLogical`；
3. 调用唯一的 `TransformCurveParameterRangeWithStatus`，保留 G-05 返回的原参数区间；
4. 检查状态、证据和曲线 payload；
5. 调用 `ProjectPointToCurveWithStatus`，只传入 `tolerance.geometry`。`unitLengthEpsilon`、`relativeSingularValueEpsilon` 和 `maxSubdivisionDepth` 属于 CAD 校验或搜索预算，不能直接作为投影接口的容差参数。

Quantity 不得新增曲线适配器、参数重映射、变换后最近点求解、裁剪区间拼接或临时 `ISCCurve3d` 实现。屏幕投影使用奇异前向变换时，Quantity 不得尝试求逆恢复世界坐标。

### 11.4 测试

新增 `UnitTests/Capabilities/Geometry3d/TestTransformedCurve3d.cpp`，覆盖状态字段、参数区间边界、零长度区间、非有限输入、有限奇异变换、镜像、剪切、点值、0～2 阶导数、单次求值不可表示、包围盒覆盖、克隆所有权语义和投影入口复用。测试必须明确区分“奇异但可前向求值”和“非有限而拒绝”两种结果。

## 12. 文件改动清单

### 12.1 新增文件

- `Include/Core/CadGeometry.h`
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
- `Include/Core/Measure.h`：增加参数区间包围盒状态入口和结果类型；
- `Include/Core/Sampling.h`：增加曲线采样状态入口、结果类型和 `SCCurveSamplingOptions`，保留旧采样重载；
- `Include/Core/Validation.h`：增加 CAD 几何质量校验结果、位置类型和 `ValidateCadGeometry` 入口；
- `Include/Types/Geometry3d/SCArcSegment3d.h`：明确圆弧几何数据在 `SCCadCurve3d` 中使用 `[0,1]` 原生参数；
- `Include/Geometry3d/SCNurbsCurve3d.h`、`Source/Geometry3d/SCNurbsCurve3d.cpp`：增加周期参数规范化和契约校验，保留现有直接求值兼容语义；
- `Include/Geometry3d/ISCCurve3d.h`：补充新曲线参数域和求值失败语义的公开注释；
- `Include/Geometry.h`：引入正式公共门面；
- `CMakeLists.txt`：分别登记新增公共头、内部头和 `SCGEOMETRY_SOURCES` 中的实现源；
- `UnitTests/CMakeLists.txt`：登记能力测试、结果头独立编译和新增源文件；
- `UnitTests/Support/PublicHeadersCompile.cpp`、`UnitTests/Integration/PackageConsumer/main.cpp`：覆盖新公开接口、状态结构和能力声明；
- `docs/审查整改/H6NURBS接口说明.md`：同步周期参数兼容语义；
- Quantity 的 `03-几何展开与二维查询.md` 及缺口标记说明：在对应 Geometry 版本完成后引用正式接口。

新增能力声明放入 `Core/CadGeometry.h`：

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

M1 能力声明只打开 `bulgeToArc`、`boundsLineArcNurbs` 和 `cadValidation`；M2 在对应测试通过后打开 `boundsAffineConic`、`affineConicTransform`、`curveDepthClipping` 和 `transformedCurveView`；M3 再打开 `controlledSampling` 和 `periodicNurbsParameter`；M4 不新增能力字段，只完成跨能力验收和 Quantity 迁移。所有新增公开头必须独立编译；状态结果结构必须加入现有 `HasGeometryResultContract` 静态检查或等价检查。

## 13. 实施顺序与提交门槛

### M1

先实现公共状态、CAD 校验和内部稳定参数工具，再实现 G-01、`SCCadCurve3d` 和 G-03a。M1 必须能够在不依赖 Quantity 的情况下完成 bulge 成弧、线/圆弧/NURBS 子区间保守界和矩阵病态诊断；不得把仿射圆锥曲线、深度裁剪或 G-08 写入 M1 的能力声明。

### M2

实现 `SCAffineConic3d`、G-03b、G-05 和 `SCTransformedCurve3d`。M2 完成后，必须保持任意源参数域，G-02 接受有限可逆的病态变换，G-05 输出完整深度可见区间并直接供 G-08 使用；G-08 允许有限奇异前向变换，并将镜像、剪切、非等比缩放和该类前向变换后的曲线直接交给现有投影入口。

### M3

实现 G-07 的兼容周期参数契约，再实现 G-04 采样。M3 完成后，采样、包围盒和深度裁剪对周期参数使用同一规范化规则；预算耗尽、细分深度耗尽和周期契约失败必须可观察，`repeatPeriodicStart` 必须遵守样本预算。

### M4

完成 G-05、G-08 的跨能力验收、Quantity 接入和缺口标记迁移。只有 G-05 的区间完整性与边界证据、G-08 的参数保持与投影复用均通过后，Quantity 才能移除对应的可见片段近似或缺失标记。

每个里程碑的提交门槛：

- 公开头、实现、公共头清单、内部头清单、CMake 源文件清单和测试清单同步提交；
- 至少一个正常路径、一个大尺度路径、一个退化路径和一个非有限输入路径；
- 状态、payload 有效性、失败原因、质量字段和证据字段均有断言；
- 通过公开头独立编译、包消费者和对应能力测试；
- 至少一个跨能力闭环测试：M1 覆盖 G-03 与校验，M2 覆盖 G-03、G-05 与 G-08，M3 覆盖 G-07 与 G-04，M4 覆盖最终结果接入与 Quantity 迁移；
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
| 近远深度范围内的可见曲线 | `ClipCurveToDepthRangeWithStatus`、`TransformCurveParameterRangeWithStatus` | 只消费完整 `visibleIntervals` 和边界证据，再按原参数区间调用 G-08；不得在 Quantity 拼接区间或复制裁剪算法 |
| CAD 几何诊断 | `ValidateCadGeometry` | 使用枚举和索引生成中文诊断，不解析 Geometry 内部字符串 |
| 周期 NURBS 参数 | `NormalizeParameter` | 所有 CAD 求值、采样、包围盒和深度裁剪统一调用规范化规则；现有直接求值保持兼容 |
| 动态观变换曲线 | `TransformCurveParameterRangeWithStatus` | 不在 Quantity 创建适配器或最近点算法，允许有限奇异前向变换并直接复用 `ProjectPointToCurveWithStatus`，投影只接收 `tolerance.geometry` |

Geometry 发布后，Quantity 必须在 `03-几何展开与二维查询.md` 中按 `SCCadGeometryCapabilities.algorithmVersion` 和能力字段引用正式接口；只有对应能力字段打开、能力测试通过且状态契约已发布时，才能移除缺口标记。

## 15. 当前文档状态

本实施文档已完成开发前修订，已补齐 G-05 深度区间裁剪、三维统一曲线输入、G-02 病态可逆变换策略、周期采样选项、投影容差转换、能力声明范围和跨能力验收门槛。本文仍是实施方案，不代表任何代码能力已经完成。

按照仓库 `AGENTS.md` 的离线生成规则，本次只修改文档，未编译、未运行程序、未运行测试，也未修改 `build/` 或生成目录。实现完成后应另行建立实施与验收记录。