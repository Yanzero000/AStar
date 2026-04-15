# 代理移动与 RVO/ORCA 避障算法技术文档

> 实现文件：`Systems/AgentMovementSystem.cs`、`Utility/ASLine.cs`、`ASAgent.cs`
> 依赖模块：KNN（邻居查询）、Unity Physics（射线检测）

---

## 一、模块概述

`AgentMovementSystem` 是整个寻路框架的**执行层**，负责驱动代理在规划好的路径上实际移动，并处理多代理场景中的碰撞避让。系统每帧执行，分为四个阶段：

```
阶段 1：路径结果同步 + 动态目标追踪
阶段 2：无避障代理的移动（简单路径跟随）
阶段 3：KD-Tree 构建 + K 近邻查询（为 ORCA 准备邻居数据）
阶段 4：RVO 避障代理的移动（ORCA 算法核心）
```

### 两种代理类型对比

| 特性 | 普通代理（无 ASAvoidanceAgent） | 避障代理（有 ASAvoidanceAgent） |
|------|--------------------------------|--------------------------------|
| 标识组件 | 无 `ASAvoidanceAgent` | 有 `ASAvoidanceAgent` |
| 运动阶段 | 阶段 2 | 阶段 4 |
| 避障方式 | 无（路径固定） | ORCA 算法动态调整速度 |
| KNN 查询 | 不参与 | 每帧查询 K 个最近邻 |
| 性能开销 | 低 | 高（KNN + ORCA 线性规划） |
| 适用场景 | 独立移动的单体代理 | 密集群体移动场景 |

---

## 二、核心数据组件

### 2.1 ASAgent（代理基础属性）

```csharp
public struct ASAgent : IComponentData
{
    public float MaxSpeed;                     // 最大移动速度（单位/秒）
    public float Radius;                       // 物理半径（碰撞计算 + 到达判定）
    public float Height;                       // 高度（决定 Y 轴悬浮位置 = Height/2）
    public float TurnSpeed;                    // 转向速度（度/秒）
    public float NextTargetTouchDistance;      // 路径点切换阈值（< 0 时自动使用 NodeSize）
    public float StoppingDistance;             // 停止距离（到达终点判定）
    public bool IgnoreAvoidanceWhenDestReached;// 到达后是否停止被其他代理避让
    public float3 CurrentVelocity;             // 当前帧实际速度（系统每帧更新）
}
```

### 2.2 ASPathFollower（路径跟随状态）

```csharp
public struct ASPathFollower : IComponentData
{
    public bool PathAvailable;   // 是否有可用路径
    public int TargetIndex;      // 当前追踪的路径点索引（在 ASPathBufferComponent 中）
    public bool DestinationReached; // 是否已到达目的地
}
```

### 2.3 ASAvoidanceAgent（避障参数）

```csharp
public struct ASAvoidanceAgent : IComponentData
{
    public float TimeHorizon; // 碰撞预测时间窗口（秒），推荐 2.0
                              // 值越大：越早开始规避，路径更平滑但可能过于保守
                              // 值越小：只在即将碰撞时才规避，路径更直接但可能抖动
}
```

### 2.4 ASLine（ORCA 速度约束线）

```csharp
public struct ASLine
{
    public float2 Direction; // 约束线的方向向量（2D XZ 平面）
    public float2 Point;     // 约束线上的参考点（2D XZ 平面）
}
```

ORCA 线定义了一个**半平面约束**：代理的最终速度必须位于约束线的某一侧，即满足：

```
cross(Direction, velocity - Point) >= 0
等价于：det([Direction, velocity - Point]) >= 0
```

---

## 三、阶段 1：路径结果同步与动态目标追踪

### 3.1 路径结果同步

每帧检查各代理对应的**寻路操作 Entity**是否完成：

```csharp
foreach (代理 Entity):
  if RequestEntity 存在 && FinishedSearch == true:
    if PathFound == true:
      // 将操作 Entity 的路径缓冲区复制到代理自身缓冲区
      agentPathPoints.Clear()
      for each point in reqPathPoints:
          agentPathPoints.Add(point)

      pathFollower.PathAvailable = true
      pathFollower.TargetIndex = 0        // 从路径起点开始
      pathFollower.DestinationReached = false

    // 无论是否找到路径，都销毁临时操作 Entity
    ecb.DestroyEntity(RequestEntity)
```

**为什么要从操作 Entity 复制路径？**

操作 Entity 是临时的（PathfindingSystem 写入后即可销毁），代理 Entity 持久存在。路径数据需要保存在代理身上，让 AgentMovementSystem 后续帧持续使用，直到到达终点或重新寻路。

### 3.2 动态目标追踪（ASConstantTargetFollower）

若代理挂载了 `ASConstantTargetFollower` 组件，系统每帧检测目标 Entity 的位置变化：

```csharp
if (RecalculateOnStationary):
    // 模式 A：无论目标是否移动，每帧都重新寻路
    requester.RequestGiven = false
    requester.Destination = target.Position

else:
    // 模式 B：目标移动超过阈值（距离² > 0.01）才重新寻路
    if distancesq(target.Position, lastTargetPosition) > 0.01f:
        requester.RequestGiven = false
        requester.Destination = target.Position
        lastTargetPosition = target.Position
```

**模式 B 的阈值设计：**

`0.01f` 对应约 0.1 个单位的位移（√0.01 ≈ 0.1），避免浮点精度误差触发不必要的重新寻路。

---

## 四、阶段 2：无避障代理移动

### 4.1 移动流程

```
每个无避障代理（.WithAbsent<ASAvoidanceAgent>）：

if !PathAvailable || DestinationReached → 跳过

Step 1：Y 轴固定（防止 Y 轴漂移）
  if |Position.y - Height/2| > 0.001f → 强制 Position.y = Height/2

Step 2：获取当前目标路径点
  currentPoint = agentPath[TargetIndex].Point（Y 轴对齐高度）

Step 3：路径点切换判定
  if TargetIndex != 最后一个点：
    切换阈值 = Radius + NextTargetTouchDistance（或 NodeSize）
    if distance(Position, currentPoint) < 切换阈值 → TargetIndex++
  else（最后一个点）：
    切换阈值 = Radius + StoppingDistance
    if distance(Position, currentPoint) < 切换阈值 → TargetIndex++

Step 4：终点检测（双重保险）
  if TargetIndex > 路径长度-1 → DestinationReached = true，结束
  if distance(Position, FinalDestination) < Radius + StoppingDistance → 同上

Step 5：计算速度
  direction = normalize(currentPathPoint - Position)
  CurrentVelocity = direction * MaxSpeed

Step 6：障碍物射线检测（防穿墙）
  → 见 4.2

Step 7：更新位置和旋转
  Position += CurrentVelocity * DeltaTime
  Rotation = slerp(Rotation, LookRotation(direction), angularStep)
```

### 4.2 障碍物射线检测（防穿墙）

A\* 路径中的节点中心连线可能穿越障碍物（例如对角线穿角），射线检测作为最后一道防线：

```csharp
bool obsAhead = physicsWorld.CastRay(new RaycastInput()
{
    Start = Position - (Up * Height),                         // 射线从代理底部发出
    End   = Position - (Up * Height) + (direction * Radius), // 向前方移动一个半径的距离
    Filter = new CollisionFilter()
    {
        CollidesWith = (uint)InaccessibleLMIndex  // 只检测不可通行层
    }
});

if (obsAhead)
    // 停止移动（当前帧不更新位置）
else
    Position += CurrentVelocity * DeltaTime
```

**射线设计：**
- 起点在代理底部（`Position - Up * Height`）：贴地面检测，避免跨越障碍物顶端
- 长度为 `Radius`：只检测最近一个 Radius 内的障碍（太长会在转弯时误判）

### 4.3 平滑旋转

```csharp
quaternion destRot = quaternion.LookRotationSafe(direction, Up);
float ang = math.angle(destRot, currentRotation);

if (|ang| > 0.01f):
    angStep = min(ang, radians(TurnSpeed * DeltaTime))  // 本帧最多转 TurnSpeed 度
    Rotation = slerp(Rotation, destRot, angStep / ang)   // 球面线性插值
```

`LookRotationSafe` 是 Unity.Mathematics 的安全版本，当方向向量为零时不会产生 NaN。

---

## 五、阶段 3：KD-Tree 构建与 K 近邻查询

### 5.1 收集避障代理位置

```csharp
NativeList<float3> avoidanceAgentsPositions = new NativeList<float3>(0, Allocator.TempJob);

// 查询所有拥有 ASAvoidanceAgent 的代理
EntityQuery avoidanceAgents = new EntityQueryBuilder(Allocator.Temp)
    .WithAll<LocalTransform, ASAvoidanceAgent>()
    .Build(ref state);

if (avoidanceAgents.IsEmpty) return; // 无避障代理则跳过整个 KNN+ORCA 阶段

NativeArray<Entity> avAgEnts = avoidanceAgents.ToEntityArray(Allocator.Temp);
for (int i = 0; i < avAgEnts.Length; i++)
    avoidanceAgentsPositions.Add(AllLocalTransforms[avAgEnts[i]].Position);
```

### 5.2 KD-Tree 构建与查询

```csharp
int kNeighbours = grid.AvoidanceNeighbours + 1; // +1 因为结果包含自身

// 构建 KD-Tree
var knnContainer = new KnnContainer(avoidanceAgentsPositions.AsArray(), false, Allocator.TempJob);
new KnnRebuildJob(knnContainer).Schedule().Complete();

// 批量查询：每个代理查询 kNeighbours 个最近邻
var results = new NativeArray<int>(avoidanceAgentsPositions.Length * kNeighbours, Allocator.TempJob);
var batchQueryJob = new QueryKNearestBatchJob(knnContainer, avoidanceAgentsPositions.AsArray(), results);
batchQueryJob.ScheduleBatch(agentCount, agentCount / 32).Complete();
```

**结果布局：**

```
results 是扁平数组：
results[i * kNeighbours + j] = 代理 i 的第 j 个近邻在 avAgEnts 中的索引

例：5个代理，kNeighbours=3（含自身）：
  results[0,1,2]：代理0的近邻（含自身）
  results[3,4,5]：代理1的近邻
  results[6,7,8]：代理2的近邻
  ...
```

### 5.3 邻居过滤与写入

```csharp
for (int i = 0; i < avAgEnts.Length; i++)
{
    Entity e = avAgEnts[i];
    DynamicBuffer<ASAgentNeighboursBufferComponent> neighbours = AllAgentsNeighbours[e];
    neighbours.Clear();

    for (int j = 0; j < kNeighbours; j++)
    {
        Entity otherEntity = avAgEnts[results[i * kNeighbours + j]];

        if (e == otherEntity) continue; // 排除自身

        // 排除"已到达目的地且设置了IgnoreAvoidanceWhenDestReached"的静止代理
        if (AllPathFollowers[otherEntity].DestinationReached &&
            AllAgents[otherEntity].IgnoreAvoidanceWhenDestReached) continue;

        neighbours.Add(new ASAgentNeighboursBufferComponent() { Agent = otherEntity });
    }
}
```

---

## 六、阶段 4：ORCA 避障算法

### 6.1 理论基础

ORCA（**O**ptimal **R**eciprocal **C**ollision **A**voidance）是 RVO2 论文中的算法，核心思想：

```
对于代理 A 和代理 B 之间的碰撞风险：
  - 双方各承担一半的避让责任
  - A 的速度调整量 = 总需调整量的 50%
  - B 的速度调整量 = 总需调整量的 50%
  → "互惠"（Reciprocal）

这样双方同时调整，无需通信协调，各自独立计算即可避免碰撞
```

ORCA 将每个邻居代理转化为一条**速度约束线（ORCA 线）**，最终通过**线性规划**找到满足所有约束且最接近理想速度的最优速度。

### 6.2 速度障碍（Velocity Obstacle）概念

```
时间窗口 τ = TimeHorizon（预测未来 τ 秒内的碰撞）

对代理 A（当前位置 pA）和代理 B（当前位置 pB）：
  相对位置 relPos = pB - pA
  合并半径 r = rA + rB

  速度障碍 VO：所有会在 τ 秒内导致碰撞的相对速度的集合
  几何形状：以 relPos/τ 为顶点，以 r/τ 为底圆半径的截锥（truncated cone）

  截锥示意（2D 速度空间）：
            ┌──────────────┐
            │  碰撞区域    │     ← 进入此区域的速度 = 会碰撞
            │   （截锥）   │
            └──────────────┘
     ──────────────────────────── 速度空间原点（静止）
```

### 6.3 CalculateFinalVelocity（ORCA 核心实现）

#### 输入参数

| 参数 | 说明 |
|------|------|
| `orcaLines` | 输出：生成的所有 ORCA 约束线列表 |
| `agent` | 当前代理属性（速度、半径等） |
| `avoidanceAgent` | 避障参数（TimeHorizon） |
| `agentNeighbours` | 当前帧 KNN 查询到的邻居列表 |
| `optimalVel` | 理想速度方向（单位向量，朝向当前路径点） |
| `newVelocity` | 输出：ORCA 计算后的最优速度 |

#### 对每个邻居代理的处理

```
relativePosition = otherPosition - myPosition        （2D XZ 平面）
relativeVelocity = myVelocity - otherVelocity        （相对速度）
distSq = |relativePosition|²
combinedRadius = myRadius + otherRadius
```

**情况 1：代理未重叠（`distSq > combinedRadius²`）**

```
invTimeHorizon = 1 / TimeHorizon

w = relativeVelocity - invTimeHorizon * relativePosition
    （w 是相对速度在截锥坐标系中的位移向量）

dotProduct1 = dot(w, relativePosition)

if dotProduct1 < 0 && dotProduct1² > combinedRadius² * |w|²:
    // w 指向截锥底部圆（情况 A：速度已在截锥圆内部）
    unitW = normalize(w)
    line.Direction = perp(unitW)                       // 切线方向（垂直 w）
    u = (r/τ - |w|) * unitW                            // 推出圆的最短向量
else:
    // w 在截锥腿附近（情况 B：速度在截锥腿旁边）
    leg = sqrt(distSq - combinedRadius²)               // 切线长度（从 A 到切点）

    if det(relativePosition, w) > 0:
        // w 在截锥左腿外
        line.Direction = (relPos.x*leg - relPos.y*r, relPos.x*r + relPos.y*leg) / distSq
    else:
        // w 在截锥右腿外
        line.Direction = -(relPos.x*leg + relPos.y*r, -relPos.x*r + relPos.y*leg) / distSq

    dotProduct2 = dot(relativeVelocity, line.Direction)
    u = dotProduct2 * line.Direction - relativeVelocity

// ORCA 线的参考点（互惠：各承担一半责任）
line.Point = myVelocity + 0.5 * u
orcaLines.Add(line)
```

**截锥几何图解：**

```
速度空间（2D）：
              • relPos/τ（截锥顶点）
             / \
            /   \
    左腿  /     \  右腿
          /  截锥  \
         /   内部   \
        ─────────────  底部圆（半径 r/τ）

w = 当前相对速度 - relPos/τ：
  情况 A（w 在圆内）：最短逃逸方向 = 法线（垂直圆边界）
  情况 B（w 在腿旁）：最短逃逸方向 = 沿腿的切线方向
```

**情况 2：代理已重叠（`distSq <= combinedRadius²`）**

```
// 紧急情况：代理已经重叠，使用当前时间步长（而非 TimeHorizon）
invTimeStep = 1 / deltaTime

w = relativeVelocity - invTimeStep * relativePosition
unitW = normalize(w)

line.Direction = perp(unitW)
u = (r * invTimeStep - |w|) * unitW

// 互惠各承担一半
line.Point = myVelocity + 0.5 * u
orcaLines.Add(line)
```

### 6.4 线性规划求最优速度

生成所有 ORCA 约束线后，通过线性规划在以下约束下找最优速度：

```
约束 1：速度大小 ≤ MaxSpeed（速度在半径为 MaxSpeed 的圆内）
约束 2：对每条 ORCA 线，速度在其半平面内
  即：det(line.Direction, velocity - line.Point) ≤ 0

目标：最小化 |velocity - idealVelocity|²
      等价于找最接近 optimalVel * MaxSpeed 的合法速度
```

#### FindSubOptimalPath（第一阶段：增量线性规划，O(n²)）

```
初始化：
  if |optimalVel| > MaxSpeed:
    result = normalize(optimalVel) * MaxSpeed  // 截断到速度圆上
  else:
    result = optimalVel                         // 直接使用理想速度

for i = 0 to lines.Length-1:
  // 检查当前结果是否违反约束线 i
  if det(lines[i].Direction, lines[i].Point - result) > 0:
    // 违反了约束线 i，在线 i 上重新求最优点
    tempResult = result
    if !FindOptimalPath(lines, i, ...):
      result = tempResult
      return i          // 返回失败的约束线索引（触发第二阶段）

return lines.Length   // 全部满足
```

#### FindOptimalPath（单条约束线上的最优点）

```
// Step 1：约束线与速度圆（半径 MaxSpeed）求交
dotProduct = dot(lines[lineNo].Point, lines[lineNo].Direction)
discriminant = dotProduct² + MaxSpeed² - |lines[lineNo].Point|²

if discriminant < 0: return false  // 约束线完全在速度圆外，无解

sqrtD = sqrt(discriminant)
tLeft  = -dotProduct - sqrtD        // 左交点参数
tRight = -dotProduct + sqrtD        // 右交点参数

// Step 2：用之前所有约束线进一步缩小合法范围
for i = 0 to lineNo-1:
    denominator = det(lines[lineNo].Direction, lines[i].Direction)
    numerator   = det(lines[i].Direction, lines[lineNo].Point - lines[i].Point)

    if |denominator| ≤ ε（平行线）:
        if numerator < 0: return false  // 反向平行，无交集
        continue

    t = numerator / denominator         // 两线交点在 lineNo 上的参数

    if denominator ≥ 0: tRight = min(tRight, t)  // 缩小右边界
    else:               tLeft  = max(tLeft,  t)  // 缩小左边界

    if tLeft > tRight: return false  // 合法范围为空

// Step 3：在合法范围内找最优点（最接近 optVelocity）
t = dot(lines[lineNo].Direction, optVelocity - lines[lineNo].Point)
t = clamp(t, tLeft, tRight)
result = lines[lineNo].Point + t * lines[lineNo].Direction
```

**参数 t 的几何意义：**

```
约束线：lines[lineNo].Point + t * lines[lineNo].Direction（t ∈ ℝ）

tLeft 到 tRight：约束线上的合法区间（与速度圆交集 + 与之前约束线的交集）

最优 t = 把 optVelocity 投影到约束线上的参数
       = dot(Direction, optVelocity - Point)
```

#### FindSubOptimalPathWithLines（第二阶段：处理过度约束，O(n³)）

当所有 ORCA 约束同时满足是**不可能**的（代理被"包围"，无论往哪走都会碰到某人），进入第二阶段：

```
目标：找到违反约束最少的速度（"最小伤害"原则）

for i = beginLine to lines.Length-1:
    // 检查当前结果对约束 i 的违反程度
    violation = det(lines[i].Direction, lines[i].Point - result)

    if violation > previousMaxViolation:
        // 约束 i 被严重违反，需要重新处理

        projLines = []    // 构建投影约束集合

        // 保留障碍物约束线（不投影）
        projLines.Add(lines[0..numObstLines])

        // 将代理约束线投影到约束线 i 上
        for j = numObstLines to i-1:
            determinant = det(lines[i].Direction, lines[j].Direction)

            if |determinant| ≤ ε（平行）:
                if dot(lines[i].Direction, lines[j].Direction) > 0:
                    continue  // 同向：约束 j 被 i 覆盖
                else:
                    line.Point = 0.5 * (lines[i].Point + lines[j].Point)  // 反向：取中点
            else:
                // 计算两线交点作为投影点
                line.Point = lines[i].Point + det(lines[j].Direction, lines[i].Point - lines[j].Point) / determinant * lines[i].Direction

            line.Direction = normalize(lines[j].Direction - lines[i].Direction)
            projLines.Add(line)

        // 在投影约束下，沿约束线 i 的法线方向（方向优化模式）重新求解
        dirOpt = perp(lines[i].Direction)   // 法线方向
        FindSubOptimalPath(projLines, MaxSpeed, dirOpt, directionOpt=true, ...)

        previousMaxViolation = det(lines[i].Direction, lines[i].Point - result)
```

**第二阶段的直觉理解：**

```
当存在无解时（所有约束同时满足不可能）：
  正常做法：选择一个"最不坏"的速度（违反约束最小）
  ORCA 的做法：对每条无法满足的约束，把其他约束投影到该约束线上，
              在低维度（线上）找最佳点
  效果：代理在被围困时会尽量减速/停止，而不是随机乱飞
```

### 6.5 完整 ORCA 计算流程图

```
代理 A 的 ORCA 计算（每帧）：

输入：邻居列表（来自 KNN）

for each 邻居 B:
    1. 计算 relativePosition、relativeVelocity、距离
    2. 判断情况（未重叠 / 已重叠）
    3. 计算速度修正量 u
       └─ 未重叠：u 从截锥圆或截锥腿方向
       └─ 已重叠：u 从当前相对速度方向（紧急分离）
    4. 生成 ORCA 线：
       Point = myVelocity + 0.5 * u    ← 互惠各一半
       Direction = perp(normalize(u))   ← 垂直 u 的方向

线性规划：
  第一阶段 FindSubOptimalPath：
    └─ 逐条约束线，增量求最优点
    └─ 若有约束无法满足 → 触发第二阶段

  第二阶段 FindSubOptimalPathWithLines（仅在过度约束时）：
    └─ 对无法满足的约束，投影其他约束到该约束线
    └─ 在投影约束下求"最小违反"速度

输出：newVelocity（2D）→ 转换为 newVel3（3D，Y=0）

障碍物射线检测：
  if 前方有障碍物 → newVel3 = zero
  else → Position += newVel3 * DeltaTime
```

---

## 七、运动更新细节

### 7.1 Y 轴固定

```csharp
if (math.abs(agentTransform.Position.y - agent.Height / 2) > 0.001f)
    agentTransform.Position.y = agent.Height / 2;
```

所有移动都在 XZ 平面上发生，代理的 Y 轴固定在 `Height/2`（代理中心高度）。容差 `0.001f` 防止浮点数累积误差在不必要时频繁修正。

### 7.2 路径点切换详解

```
路径 = [P0, P1, P2, P3（最终目标）]

TargetIndex = 0（当前追踪 P0）：
  if distance(Position, P0) < Radius + NextTargetTouchDistance:
    TargetIndex = 1（切换到 P1）

TargetIndex = 3（最后一个点）：
  if distance(Position, P3) < Radius + StoppingDistance:
    TargetIndex = 4 > 3 → DestinationReached = true

双重检测（精确停止）：
  即使 TargetIndex 未超出，若代理足够接近最终 Destination：
  if distance(Position, Destination) < Radius + StoppingDistance:
    → DestinationReached = true
```

`NextTargetTouchDistance < 0` 时自动使用 `NodeSize`，确保代理经过每个节点中心区域时就切换，不会卡在路径点上打转。

### 7.3 旋转平滑

```
destRot = LookRotationSafe(direction, up)   // 目标旋转
ang = angle(destRot, currentRot)            // 当前与目标的角度差

if |ang| > 0.01f:
  // 每帧最多旋转 TurnSpeed * DeltaTime 度
  angStep = min(ang, radians(TurnSpeed * DeltaTime))

  // 球面线性插值（slerp），参数 = angStep/ang 保证旋转速度恒定
  Rotation = slerp(currentRot, destRot, angStep / ang)
```

`slerp` 的参数是 `angStep / ang` 而非时间，这确保了旋转速度始终为 `TurnSpeed` 度/秒，而不会随角度大小变化。

---

## 八、性能分析

### 8.1 每帧性能开销

| 阶段 | 复杂度 | 主要开销 |
|------|--------|---------|
| 路径同步 | O(A) | A = 代理数量，简单循环 |
| 目标追踪 | O(A) | `math.distancesq` |
| 无避障移动 | O(A₁) | 射线检测 × A₁（无避障代理数） |
| KD-Tree 构建 | O(A₂ log A₂) | A₂ = 避障代理数量 |
| KNN 查询 | O(A₂ log A₂) | 批量并行 |
| ORCA 计算 | O(A₂ × K²) | K = AvoidanceNeighbours |
| 射线检测（避障） | O(A₂) | 每代理一次 CastRay |

### 8.2 ORCA 算法复杂度

| 操作 | 复杂度 | 说明 |
|------|--------|------|
| 生成 ORCA 线 | O(K) | K = 邻居数量 |
| FindSubOptimalPath | O(K²) | 每条线对之前所有线做约束 |
| FindSubOptimalPathWithLines | O(K³) | 最坏情况（过度约束） |
| 单个代理总计 | O(K³) 最坏 / O(K²) 通常 | K 通常 ≤ 10 |
| 所有代理总计 | O(A₂ × K²) 到 O(A₂ × K³) | 实际性能很好 |

### 8.3 AvoidanceNeighbours 调优建议

| 值 | 效果 | 性能 |
|----|------|------|
| 4 | 基础避障（适合稀疏场景） | 低 |
| 8 | 标准避障（推荐值） | 中 |
| 16 | 高质量避障（密集人群） | 较高 |
| > 20 | 过度计算，收益递减 | 高 |

### 8.4 TimeHorizon 对行为的影响

```
TimeHorizon = 1s（短）：    TimeHorizon = 5s（长）：
  代理只在即将碰撞时才         代理很早就开始绕行，
  开始规避，路径更直接，       路径更平滑但会做出
  但可能出现抖动              "没必要"的大幅绕行
    
建议值：2s（平衡）
```

---

## 九、已知限制与优化空间

### 9.1 已知问题

| 问题 | 描述 | 影响 |
|------|------|------|
| KD-Tree 每帧重建 | 代理位置每帧变化，必须每帧重建 KD-Tree | 在代理数量 > 500 时可能产生显著开销 |
| ORCA 不考虑静态障碍物 | 只对代理之间做 ORCA，不对墙壁做速度约束 | 靠墙时 ORCA 可能失效，依赖射线检测补救 |
| 射线检测仅向正前方 | 只发一条射线，不检测侧面 | 侧面穿墙风险（实际场景较少） |
| 过度约束时无法完全满足 | 代理数量过多时，第二阶段线性规划也可能是近似解 | 密集场景代理可能轻微重叠 |

### 9.2 潜在优化方向

1. **KD-Tree 增量更新**：代理移动幅度小时，不重建整棵树，只更新位移较大的节点
2. **空间分区（空间哈希）**：用简单的空间哈希替代 KD-Tree，在代理均匀分布时更快
3. **ORCA 并行化**：不同代理的 ORCA 计算互不依赖，可用 `IJobParallelFor` 并行
4. **LOD 避障**：远处代理使用简化避障（减少 K）或完全跳过避障计算
