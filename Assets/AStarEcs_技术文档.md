# Unity A* ECS 寻路系统 + RVO 多代理避障 — 完整技术文档

> **项目名称**：AStarEcs
> **技术栈**：Unity DOTS（ECS + Burst + Jobs）+ Unity Physics + RVO/ORCA
> **适用版本**：Unity 2022.x 及以上（需要 Entities、Physics 包）

---

## 目录

1. [项目概述](#1-项目概述)
2. [架构总览](#2-架构总览)
3. [核心数据结构](#3-核心数据结构)
4. [系统流水线](#4-系统流水线)
5. [A* 寻路算法详解](#5-a-寻路算法详解)
6. [RVO/ORCA 避障算法详解](#6-rvoorca-避障算法详解)
7. [KD-Tree 近邻搜索](#7-kd-tree-近邻搜索)
8. [地形感知与网格管理](#8-地形感知与网格管理)
9. [Authoring 与烘焙系统](#9-authoring-与烘焙系统)
10. [Demo 场景说明](#10-demo-场景说明)
11. [性能优化设计](#11-性能优化设计)
12. [参数配置指南](#12-参数配置指南)
13. [数据流图](#13-数据流图)
14. [代码文件索引](#14-代码文件索引)

---

## 1. 项目概述

本项目是一个基于 **Unity DOTS（面向数据的技术栈）** 实现的高性能多代理寻路与避障系统，具备以下核心特性：

| 特性 | 说明 |
|------|------|
| **A* 网格寻路** | 支持对角线移动、地形惩罚、目标不可达自动重定向 |
| **RVO/ORCA 避障** | 基于互惠速度障碍的多代理实时碰撞避免 |
| **岛屿连通性分析** | 自动检测不可互达的区域，防止无效寻路 |
| **Burst + Job 并行** | 所有热路径使用 Burst 编译，寻路操作并行化 |
| **ECS 架构** | 数据与逻辑分离，缓存友好，支持大规模代理（数百个） |
| **动态障碍物** | 运行时添加/移动障碍物后可触发网格刷新 |
| **目标持续追踪** | 内置 `ASConstantTargetFollower` 支持跟随动态目标 |

---

## 2. 架构总览

```
┌─────────────────────────────────────────────────────────────┐
│                      Unity DOTS ECS World                    │
├─────────────────────┬───────────────────────────────────────┤
│      组件层           │              系统层                   │
│                     │                                       │
│  ASGrid             │  [1] CheckObstaclesSystem             │
│  ASNode             │       ↓ 物理 OverlapBox 扫描障碍物      │
│  ASAgent            │  [2] CheckNodeIslandSystem             │
│  ASPathFollower     │       ↓ BFS 连通区域分析               │
│  ASPathfinding-     │  [3] PathfindingRequestSystem          │
│    Requester        │       ↓ 收集请求 → 操作队列            │
│  ASAvoidanceAgent   │  [4] PathfindingSystem                 │
│  ASLine (ORCA)      │       ↓ 并行 A* Job                   │
│  KnnContainer       │  [5] AgentMovementSystem               │
│  NativeMinHeap      │       ↓ KNN + ORCA + 物理移动          │
└─────────────────────┴───────────────────────────────────────┘
```

### 系统执行顺序

```
每帧 Update 顺序：
CheckObstaclesSystem → CheckNodeIslandSystem → PathfindingRequestSystem
→ PathfindingSystem → AgentMovementSystem
```

---

## 3. 核心数据结构

### 3.1 ASNode — 网格节点

```csharp
public struct ASNode : IEquatable<ASNode>, IHeapItem<ASNode>
{
    bool IsAccessible;      // 是否可通行
    int X, Y;               // 网格坐标（列, 行）
    int GCost;              // 从起点的实际移动代价
    int HCost;              // 到终点的启发式估计代价
    int Penalty;            // 地形惩罚值（高斯模糊后）
    int HeapIndex;          // 在最小堆中的位置（O(1) 访问）
    int PreviousNodeIndex;  // 父节点索引（路径回溯用）
}
```

**F 代价** = GCost + HCost
**节点存储**：以一维数组存储二维网格，索引规则：
- 若 `NodeXCount > NodeYCount`：`index = x + y * d`
- 否则：`index = y + x * d`
（其中 `d = max(NodeXCount, NodeYCount)`）

---

### 3.2 ASGrid — 网格单例组件

| 字段 | 类型 | 说明 |
|------|------|------|
| `Width / Height` | float | 网格总尺寸（世界单位） |
| `NodeXCount / NodeYCount` | int | 节点数量（= 尺寸 / 节点大小） |
| `NodeSize` | float | 单个节点边长 |
| `InaccessibleLMIndex` | int | 不可通行层 LayerMask（int 值） |
| `PenaltyLMIndex` | int | 惩罚层 LayerMask（int 值） |
| `AvoidanceNeighbours` | int | RVO 最大邻居数（推荐 4-10） |
| `DifferentIslandsPolicy` | enum | 跨岛屿寻路策略 |
| `TargetInaccessibleSearchTolerance` | int | 不可达目标搜索半径（推荐 10-20） |
| `RefreshGrid` | bool | 触发网格重新扫描 |
| `RefreshIslands` | bool | 触发岛屿重新分析 |

---

### 3.3 ASAgent — 代理组件

| 字段 | 类型 | 说明 |
|------|------|------|
| `MaxSpeed` | float | 移动速度（单位/秒） |
| `Radius` | float | 物理半径（路径点判断 + RVO） |
| `Height` | float | 高度（Y 轴固定在 Height/2） |
| `TurnSpeed` | float | 转向速度（度/秒） |
| `NextTargetTouchDistance` | float | 中间路径点切换距离（负值 = Grid.NodeSize） |
| `StoppingDistance` | float | 最终停止距离 |
| `IgnoreAvoidanceWhenDestReached` | bool | 到达后不参与避障（性能优化） |
| `CurrentVelocity` | float3 | 当前速度（系统每帧更新） |

---

### 3.4 ASLine — ORCA 速度约束线

```csharp
public struct ASLine
{
    float2 Direction;  // 约束线方向向量（XZ 平面）
    float2 Point;      // 约束线上的参考点
}
```

代理的合法速度必须位于约束线的左侧（满足 `cross(Direction, velocity - Point) >= 0`）。

---

### 3.5 NativeMinHeap — A* Open Set 最小堆

基于 `NativeArray` 的泛型最小堆，支持 Burst 编译：

| 操作 | 时间复杂度 |
|------|-----------|
| `Add` | O(log n) |
| `PopFirstItem` | O(log n) |
| `Contains` | O(1)（通过 HeapIndex） |
| `UpdateItem` | O(log n) |

---

## 4. 系统流水线

### 4.1 CheckObstaclesSystem — 障碍物检测系统

**触发条件**：`ASGrid.RefreshGrid = true`（初始化 + 障碍物变化时）

**执行流程**：

```
for each Node (x, y):
    1. 重置节点：IsAccessible = true, Penalty = 0
    2. OverlapBox 物理查询（节点中心，大小 = NodeSize）
       ├─ 检测 InaccessibleLayer → IsAccessible = false, Penalty = obstacle.PenaltyOnObstacleValue
       └─ 检测 PenaltyLayer → Penalty += penalty.PenaltyValue

3. BlurPenalties(blurSize=3)：
   ├─ 水平方向箱式滤波（滑动窗口 O(N)）
   └─ 垂直方向箱式滤波（滑动窗口 O(N)）

4. RefreshIslands = true（触发下一系统）
```

**高斯模糊（箱式滤波近似）**：

将集中在障碍物上的高惩罚值平滑扩散到周边 3 格内，使路径自然远离障碍物边缘。
- 核大小：2×3+1 = 7×7
- 算法复杂度：O(N)（利用滑动窗口，而非朴素的 O(N×49)）

---

### 4.2 CheckNodeIslandSystem — 岛屿分析系统

**触发条件**：`ASGrid.RefreshIslands = true`

**算法**：BFS 洪水填充

```
visited[] = all false
islandID = 0

for each node (x, y):
    if not visited[x,y] and node.IsAccessible:
        BFS from (x, y):
            ← 标记所有连通可通行节点为 islandID
            ← 不可通行节点也赋予 islandID（边界标记）
        islandID++
```

**用途**：`PathfindingRequestSystem` 使用 IslandID 检查起点与终点是否连通，防止向不可能完成的寻路操作浪费时间。

---

### 4.3 PathfindingRequestSystem — 寻路请求调度系统

**职责**：将代理的寻路请求汇总到全局队列，并以受控速率提交给寻路系统。

**关键设计**：
- **时间分片**：`MaxPathfindingOpsPerFrame` 限制每帧最多创建的操作 Entity 数量，防止单帧卡顿
- **去重更新**：若队列中已有同一代理的请求，更新起点坐标而非重复添加
- **岛屿检查**：DontPath 策略下，不同岛屿的请求在此直接丢弃（无需进入 A* 运算）

```
每帧执行：
for each agent with RequestGiven == false:
    1. 岛屿检查（DontPath 策略）
    2. 将请求加入/更新 ASPathfindingOperationsBuffer 队列
    3. RequestGiven = true

取出最多 MaxPathfindingOpsPerFrame 个请求：
    创建操作 Entity { ASPathfindingOperation, ASPathfindingResult, ASPathBufferComponent }
```

---

### 4.4 PathfindingSystem — A* 寻路执行系统

**职责**：并行执行所有待处理的寻路操作（IJobParallelFor）

**并行化策略**：
- 以 Archetype Chunk 为单位调度 `ASRunParallelSearch` Job
- 每个操作 Entity 独立运行一个 `ASParallelSearch` 实例
- 每个 Job 使用**独立的节点数组副本**，消除数据竞争
- `NativeDisableContainerSafetyRestriction` 允许在并行 Job 中安全访问不同 Entity 的组件

---

### 4.5 AgentMovementSystem — 代理移动系统

这是整个系统中逻辑最复杂的部分，每帧分为 5 个阶段：

| 阶段 | 内容 |
|------|------|
| **路径结果同步** | 检查寻路操作是否完成，将路径点复制到代理缓冲区 |
| **目标追踪** | ASConstantTargetFollower 检测目标位移，触发重新寻路 |
| **无避障移动** | 沿路径点直线移动，物理射线防穿墙 |
| **KNN 邻居查询** | 构建 KD-Tree，批量查询 K 近邻，填充邻居缓冲区 |
| **RVO 避障移动** | ORCA 计算最优速度，物理射线防穿墙，移动+旋转 |

---

## 5. A* 寻路算法详解

### 5.1 启发函数

使用**切比雪夫距离 + 曼哈顿混合**启发函数，精确估计允许对角移动时的最优移动代价：

```
H(node, target):
    dx = |node.X - target.X|
    dy = |node.Y - target.Y|
    return 14 * min(dx, dy) + 10 * |dx - dy|
```

- 直线移动代价 = 10（代表 1.0 个格子）
- 斜线移动代价 = 14（代表 √2 ≈ 1.414 个格子）

### 5.2 移动代价计算

```
G(neighbor) = G(current) + NodeDistance(current, neighbor) + neighbor.Penalty
```

地形惩罚 `Penalty` 直接叠加到 G 代价，高惩罚节点的 G 代价增大，A* 自然选择惩罚更低的路径。

### 5.3 终点不可达处理

当目标节点 `IsAccessible == false` 时，执行 **BFS 扩展搜索**：

```
从不可达终点向外 BFS 扩展：
├─ 搜索范围：NodeDistance ≤ TargetInaccessibleSearchTolerance * 10
├─ 找到所有相邻可通行节点
└─ 选择距起点最近的节点作为替代终点
```

### 5.4 路径回溯

A* 完成后，通过 `PreviousNodeIndex` 链从终点追溯到起点：

```
path = []
cursor = targetNode
while cursor != startNode:
    path.add(cursor)
    cursor = nodes[cursor.PreviousNodeIndex]
path.reverse()
path.add(exactTargetWorldPosition)  // 最后一点使用精确目标坐标
```

### 5.5 未找到路径时的回退

若 Open Set 耗尽仍未到达目标（例如被障碍物完全包围），系统返回**距目标最近节点**的路径（GoToClosest 行为）。

---

## 6. RVO/ORCA 避障算法详解

### 6.1 理论基础

**RVO（Reciprocal Velocity Obstacles）** 是一种多代理碰撞避免算法。
**ORCA（Optimal Reciprocal Collision Avoidance）** 是 RVO 的扩展，通过线性规划找到最优速度。

核心思想：
- 对每对代理，各自承担**一半**的避让责任（"互惠"）
- 在速度空间中，每个避让需求产生一个**半平面约束**（ORCA 线）
- 通过线性规划在所有约束的交集（可行速度域）中找最接近理想速度的点

### 6.2 ORCA 线生成

对代理 A 和邻居代理 B：

```
relativePosition = B.position - A.position      // 相对位置（B相对A）
relativeVelocity = A.velocity - B.velocity      // 相对速度
combinedRadius   = A.radius + B.radius           // 合并碰撞半径
invTimeHorizon   = 1 / A.timeHorizon            // 时间窗口的倒数
```

**情况 1：代理未重叠（`|relativePosition|² > combinedRadius²`）**

```
w = relativeVelocity - invTimeHorizon * relativePosition

if dot(w, relativePosition) < 0 AND dot(w,relP)² > combinedRadius² * |w|²:
    // w 在截锥底圆内（正面逼近）→ 沿圆法线方向逃逸
    u = (combinedRadius * invTimeHorizon - |w|) * normalize(w)
    line.Direction = perpendicular(normalize(w))
else:
    // w 在截锥腿外 → 沿切线腿方向逃逸
    leg = sqrt(|relP|² - combinedRadius²)
    line.Direction = tangent direction (left or right leg)
    u = dot(relVel, line.Direction) * line.Direction - relVel
```

**情况 2：代理已重叠（`|relativePosition|² <= combinedRadius²`）**

```
// 使用当前时间步长进行紧急分离
invTimeStep = 1 / deltaTime
w = relativeVelocity - invTimeStep * relativePosition
u = (combinedRadius * invTimeStep - |w|) * normalize(w)
line.Direction = perpendicular(normalize(w))
```

**ORCA 线的参考点**（互惠：双方各承担一半）：

```
line.Point = A.velocity + 0.5 * u
```

### 6.3 速度优化（线性规划）

生成所有 ORCA 线后，求解：

```
maximize: similarity(newVelocity, optimalVelocity * maxSpeed)
subject to:
    |newVelocity| ≤ maxSpeed                    // 速度圆约束
    cross(line_i.Dir, line_i.Point - v) ≥ 0    // 每条 ORCA 线的半平面约束
```

**第一阶段 - FindSubOptimalPath**（2D 增量线性规划）：
- 初始解 = 理想速度（超出速度圆则截断）
- 逐条添加 ORCA 约束：若当前解违反，在该约束线上找最优投影点
- 时间复杂度：O(n²)

**第二阶段 - FindSubOptimalPathWithLines**（过度约束处理）：
- 当 n 条约束无法同时满足时，最小化违反约束的程度
- 将之前的约束线投影到当前冲突约束线上，在投影空间中重新求解

### 6.4 二维线性规划子问题（FindOptimalPath）

在约束线 `lineNo` 上找满足所有前 `lineNo-1` 条约束的最优点：

```
// 与速度圆求交，得参数范围 [tLeft, tRight]
discriminant = dot(P, D)² + R² - |P|²
tLeft  = -dot(P,D) - sqrt(discriminant)
tRight = -dot(P,D) + sqrt(discriminant)

// 逐条约束线缩小参数范围
for each previous line i:
    t_intersection = det([Di, D]) == 0 ? ±∞ : det([Di, P-Pi]) / det([D, Di])
    if det > 0: tRight = min(tRight, t)
    else:       tLeft  = max(tLeft, t)

// 在 [tLeft, tRight] 内投影理想速度
result = P + clamp(dot(D, optVel - P), tLeft, tRight) * D
```

---

## 7. KD-Tree 近邻搜索

### 7.1 数据结构

`KnnContainer` 基于 **KD-Tree（K 维树）** 实现空间近邻查询：

```
KD-Tree:
├─ 叶节点：最多 64 个点（c_maxPointsPerLeafNode = 64）
├─ 内部节点：记录分割轴（X/Y/Z）和分割坐标
└─ 排列：通过 permutation 数组隐式记录点的划分
```

**构建算法**（滑动中点分割）：

```
SplitNode(parent):
    axis = 最大边长方向（X/Y/Z）
    pivot = slidingMidpoint(points, axis):
        midPoint = (min + max) / 2
        若所有点在同侧：移动 pivot 到极值
    left  = [min, pivot) 侧的点
    right = [pivot, max) 侧的点
```

**分割复杂度**：O(n)（Hoare 类似划分算法）

### 7.2 K 近邻查询

`QueryKNearest` 使用**优先队列启发式搜索**：

```
MinHeap 存储待访问节点（按与查询点的距离排序）
MaxHeap 存储当前 K 个最优结果（按距离降序）

while MinHeap 非空:
    node = MinHeap.Pop()
    if node.distance > BSSR(当前第K近距离²):
        break  // 剪枝：无需继续搜索

    if 叶节点:
        遍历所有点，更新 MaxHeap
    else:
        将近侧子树加入 MinHeap
        若远侧子树可能更近，也加入 MinHeap
```

### 7.3 批量查询 Job（QueryKNearestBatchJob）

每帧对所有避障代理并行执行 K 近邻查询：

```csharp
// 调度方式：每批32个代理为一组
batchQueryJob.ScheduleBatch(agentCount, agentCount / 32).Complete();

// 结果格式：results[i * kNeighbours + j] = 代理 i 的第 j 近邻的索引
```

---

## 8. 地形感知与网格管理

### 8.1 坐标系转换

**网格坐标 → 世界坐标**：

```
startCorner = grid.position - right * (NodeXCount * NodeSize / 2)
                            - forward * (NodeYCount * NodeSize / 2)
worldPos = startCorner + right * (x * NodeSize + NodeSize/2)
                       + forward * (y * NodeSize + NodeSize/2)
```

**世界坐标 → 网格节点**：

```
percentX = clamp((worldX - gridX + NodeXCount * NodeSize / 2) / (NodeXCount * NodeSize), 0, 1)
x = round((NodeXCount - 1) * percentX)
// 超出网格范围时自动 clamp 到边界
```

### 8.2 惩罚高斯模糊

使用**可分离箱式滤波**近似高斯模糊，时间复杂度 O(N)：

```
第一遍（水平）：
for each row y:
    sliding_window_sum = sum of [x-3, x+3]
    horizontal[x,y] = sliding_window_sum / kernelSize

第二遍（垂直）：
for each col x:
    sliding_window_sum = sum of horizontal[x, y-3..y+3]
    blurred[x,y] = sliding_window_sum / kernelSize

final_penalty = round(blurred[x,y] / kernelSize²)
```

### 8.3 岛屿策略

| 策略 | 行为 | 适用场景 |
|------|------|----------|
| `DontPath` | 不同岛屿的请求直接丢弃 | 大多数场景（性能好） |
| `GoToClosest` | 寻路到起点岛屿上距目标最近的节点 | 需要尽量靠近目标的场景 |

---

## 9. Authoring 与烘焙系统

Unity DOTS 使用 **SubScene + Baker** 将 MonoBehaviour 参数转换为 ECS 组件。

### 9.1 GridAuthoring → GridBaker

挂载在 Grid GameObject 上，烘焙时：

```
创建 Entity，添加：
├─ ASGrid（网格参数）
├─ ASPathfindingParameters（每帧最大操作数）
├─ ASPathfindingOperationsBuffer（寻路请求队列，初始空）
├─ ASNodeIslandIDBufferComponent（岛屿 ID，初始空）
└─ ASGridNodesBufferComponent（节点数组，初始化为全部可通行）
    共 NodeXCount × NodeYCount 个节点
```

### 9.2 ASAgentAuthoring → ASAgentBaker

挂载在 Agent GameObject 上，烘焙时：

```
创建 Entity，添加：
├─ ASAgent（速度、半径、高度等）
├─ ASPathFollower（路径跟随状态，初始 PathAvailable=false）
├─ ASPathfindingRequester（目标点，初始 RequestGiven=!HasInitialDestination）
├─ ASPathBufferComponent（路径点缓冲区，初始空）
└─ （若 ActivateAvoidance=true）：
    ├─ ASAvoidanceAgent（TimeHorizon=2）
    └─ ASAgentNeighboursBufferComponent（邻居缓冲区，初始空）
```

---

## 10. Demo 场景说明

### 10.1 CircleOfAgents（圆形代理演示）

- **规模**：约 330 个代理，分4圈排列
- **目标**：每个代理前往对面位置（穿越密集人群）
- **配置**：`IgnoreAvoidanceWhenDestReached = true`（到达后不参与避障，减少计算量）
- **效果**：测试高密度场景下的 ORCA 避障效果

### 10.2 GroupTarget（群体追踪演示）

- **规模**：约 40 个代理，分2圈排列
- **目标**：所有代理追踪由方向键控制的移动球体
- **组件**：`ASConstantTargetFollower`（持续追踪，目标移动时自动重新寻路）
- **效果**：测试动态目标追踪和群体移动

---

## 11. 性能优化设计

### 11.1 Burst 编译

所有计算密集型系统均标注 `[BurstCompile]`：
- 生成 SIMD 向量化原生代码
- 消除装箱/拆箱和 GC 压力
- 寻路 Job：`[BurstCompile(CompileSynchronously = true)]`

### 11.2 并行化

| 操作 | 并行方式 |
|------|----------|
| A* 寻路 | `IJobParallelFor`（每个操作独立线程） |
| KNN 查询 | `IJobParallelForBatch`（批次并行） |

### 11.3 内存布局

- `ASGridNodesBufferComponent`：`[InternalBufferCapacity(0)]` 将数据存放在堆上，避免 Chunk 扩张
- `NativeMinHeap`：基于 `NativeArray` 的连续内存，缓存友好
- `ComponentLookup` / `BufferLookup`：在 `OnCreate` 中缓存，每帧仅调用 `Update`

### 11.4 操作分时

`MaxPathfindingOpsPerFrame` 限制每帧寻路操作数，将大量请求分散到多帧处理，避免单帧卡顿。

### 11.5 避障优化

- `IgnoreAvoidanceWhenDestReached`：代理到达目的地后不再参与 ORCA 计算
- KNN 近邻数量限制（`AvoidanceNeighbours`）：控制 ORCA 线数量，平衡精度与性能

---

## 12. 参数配置指南

### 12.1 Grid 参数

```
NodeSize：
├─ 越小：路径越精确，但节点数量呈平方增长（性能敏感）
├─ 越大：路径更粗糙，性能更好
└─ 推荐：代理半径的 2-4 倍

AvoidanceNeighbours：
├─ 越多：避障越精确，但每帧计算量增加
└─ 推荐：4-10

TargetInaccessibleSearchTolerance：
├─ 越大：能找到更远的替代终点
└─ 推荐：10-20（随网格密度增大）

MaxPathfindingOpsPerFrame：
├─ 代理少（<50）：可设为代理总数
├─ 代理多（>100）：推荐 5-20，分帧处理
└─ 影响：值越小响应越慢，值越大单帧越卡
```

### 12.2 Agent 参数

```
NextTargetTouchDistance：
├─ 推荐设为 NodeSize 或负值（自动使用 NodeSize）
├─ 太小：代理会停在路径点附近反复判断
└─ 太大：代理会过早切换路径点，产生穿越感

StoppingDistance：
├─ 推荐 0.1 - 0.5（根据代理大小调整）
└─ 避免设为 0（可能导致永远不停）

TimeHorizon（ASAvoidanceAgent）：
├─ 越大：更早开始避让，路径更平滑但绕路更多
└─ 推荐：1.5 - 3
```

---

## 13. 数据流图

```
用户设置目的地
    ↓
ASPathfindingRequester.RequestGiven = false
    ↓
PathfindingRequestSystem（每帧）
    ├─ 岛屿检查（DontPath 策略）
    ├─ 加入全局操作队列
    └─ 创建操作 Entity（含 ASPathfindingOperation）
           ↓
PathfindingSystem（并行 Job）
    ├─ 若目标不可达 → BFS 找替代终点
    ├─ A* 主循环（Open/Closed Set）
    ├─ 路径回溯
    └─ 写入 ASPathBufferComponent + ASPathfindingResult
           ↓
AgentMovementSystem
    ├─ 读取结果 → 复制路径到代理缓冲区
    ├─ 路径点追踪（TargetIndex 递增）
    ├─ KNN 邻居查询（仅避障代理）
    ├─ ORCA 速度计算（每个邻居一条约束线）
    ├─ 线性规划求最优速度
    ├─ 物理射线防穿墙
    └─ 更新 LocalTransform.Position + Rotation
```

---

## 14. 代码文件索引

| 文件路径 | 说明 |
|----------|------|
| `Athomield/AStar/ASAgent.cs` | 代理相关组件定义（ASAgent, ASPathFollower, ASPathfindingRequester, ASAvoidanceAgent, ASConstantTargetFollower, ASAgentNeighboursBufferComponent） |
| `Athomield/AStar/ASGrid.cs` | 网格组件（ASGrid, ASNode, ASGridNodesBufferComponent, ASNodeIslandIDBufferComponent） |
| `Athomield/AStar/ASObstacle.cs` | 障碍物组件 |
| `Athomield/AStar/ASPenalty.cs` | 地形惩罚组件 |
| `Athomield/AStar/ASPathfindingOperation.cs` | 寻路操作相关组件（ASPathfindingOperation, ASPathBufferComponent, ASPathfindingResult, ASPathfindingOperationsBuffer） |
| `Athomield/AStar/Systems/CheckObstaclesSystem.cs` | 障碍物检测 + 高斯模糊惩罚 |
| `Athomield/AStar/Systems/CheckNodeIslandSystem.cs` | 连通区域分析（BFS） |
| `Athomield/AStar/Systems/PathfindingRequestSystem.cs` | 寻路请求调度（时间分片） |
| `Athomield/AStar/Systems/PathfindingSystem.cs` | A* 并行寻路算法 |
| `Athomield/AStar/Systems/AgentMovementSystem.cs` | 代理移动 + KNN + ORCA 避障 |
| `Athomield/AStar/Utility/GridUtility.cs` | 网格坐标工具函数 |
| `Athomield/AStar/Utility/NativeMinHeap.cs` | A* Open Set 最小堆 |
| `Athomield/AStar/Utility/ASLine.cs` | ORCA 速度约束线结构 |
| `Athomield/AStar/Utility/PathfindingUtility.cs` | 坐标系转换（3D → 2D） |
| `Athomield/AStar/Utility/KNN/KnnContainer.cs` | KD-Tree 容器（构建+查询） |
| `Athomield/AStar/Utility/KNN/KnnJobs.cs` | KNN Job 包装（单个/批量查询） |
| `Athomield/AStar/Utility/KNN/KDNode.cs` | KD-Tree 节点结构 |
| `Athomield/AStar/Utility/KNN/KDBounds.cs` | KD-Tree 节点边界盒 |
| `Athomield/AStar/Utility/KNN/MinMaxHeap.cs` | KNN 查询用的双端堆 |
| `Athomield/AStar/Utility/KNN/QueryNode.cs` | KNN 查询栈节点 |
| `Athomield/AStar/Bakers/ASAgentAuthoring.cs` | 代理 Authoring + Baker |
| `Athomield/AStar/Bakers/GridAuthoring.cs` | 网格 Authoring + Baker |
| `Athomield/AStar/Bakers/ASObstacleAuthoring.cs` | 障碍物 Authoring + Baker |
| `Athomield/AStar/Bakers/ASPenaltyAuthoring.cs` | 惩罚区域 Authoring + Baker |
| `Athomield/AStar/Debug/GridDrawGizmos.cs` | 网格可视化（Scene 视图 Gizmos） |
| `Athomield/AStar/Demos/CircleOfAgents/` | 圆形代理密集避障演示 |
| `Athomield/AStar/Demos/GroupTarget/` | 群体追踪动态目标演示 |

---

## 附录：关键算法伪代码汇总

### A* 核心循环

```python
def AStar(startNode, targetNode, nodes, grid):
    openSet = MinHeap()
    closedSet = HashSet()
    openSet.add(startNode)

    while openSet.count > 0:
        current = openSet.popMin()  # 取 F 最小节点
        closedSet.add(current)

        if current == targetNode:
            return retracePath(startNode, current)

        for neighbor in get8Neighbors(current):
            if not neighbor.IsAccessible or neighbor in closedSet:
                continue

            newG = current.G + distance(current, neighbor) + neighbor.Penalty
            if newG < neighbor.G or neighbor not in openSet:
                neighbor.G = newG
                neighbor.H = heuristic(neighbor, targetNode)
                neighbor.parent = current
                openSet.addOrUpdate(neighbor)

    return retracePath(startNode, closestNodeToTarget)
```

### ORCA 线生成（简化）

```python
def computeORCALine(agentA, agentB, timeHorizon, dt):
    relPos = agentB.pos - agentA.pos
    relVel = agentA.vel - agentB.vel
    dist = |relPos|
    cr = agentA.r + agentB.r

    if dist > cr:  # 未重叠
        w = relVel - relPos / timeHorizon
        if pointing_toward_cone(w, relPos, cr, timeHorizon):
            u = project_to_circle(w, cr / timeHorizon)
        else:
            u = project_to_cone_leg(relVel, relPos, cr)
    else:  # 已重叠
        w = relVel - relPos / dt
        u = (cr / dt - |w|) * normalize(w)

    return Line(point = agentA.vel + 0.5*u,
                direction = perpendicular(normalize(u)))
```

---

*文档生成时间：2026-04-08*
*基于项目代码详细注释生成，与代码保持同步*
