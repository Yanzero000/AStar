# AgentMovementSystem 完全解析（新手友好版）

> 适用项目：`AStar Ecs`（Unity DOTS / Entities + Unity Physics + 自研 A* + KNN + ORCA）
> 目标文件：`Assets/Athomield/AStar/Systems/AgentMovementSystem.cs`（约 813 行）
> 阅读目标：理解这个系统**每一帧做了什么**、**为什么要这样做**、**每个知识点是什么**。

---

## 目录

1. [先建立整体印象：它在流水线中的位置](#1-先建立整体印象它在流水线中的位置)
2. [新手必备前置知识](#2-新手必备前置知识)
3. [涉及的数据结构（术语速查表）](#3-涉及的数据结构术语速查表)
4. [OnCreate 与 OnUpdate 开头：准备工作](#4-oncreate-与-onupdate-开头准备工作)
5. [阶段 1：路径结果同步 + 目标追踪](#5-阶段-1路径结果同步--目标追踪)
6. [阶段 2：无避障代理的移动](#6-阶段-2无避障代理的移动)
7. [阶段 3：KD-Tree 构建与邻居查询](#7-阶段-3kd-tree-构建与邻居查询)
8. [阶段 4：RVO / ORCA 避障移动（核心）](#8-阶段-4rvo--orca-避障移动核心)
9. [辅助函数说明](#9-辅助函数说明)
10. [知识点专题讲解](#10-知识点专题讲解)
11. [参数调优速查表](#11-参数调优速查表)
12. [代码中的细节、坑与改进建议](#12-代码中的细节坑与改进建议)
13. [一帧的完整时序图](#13-一帧的完整时序图)
14. [常见问题 FAQ](#14-常见问题-faq)

---

## 1. 先建立整体印象：它在流水线中的位置

### 1.1 一句话概括

`AgentMovementSystem` 是**让代理（Agent）真正动起来的系统**：
它负责把别的系统算好的路径"拿过来"，然后每帧沿着路径点前进；如果代理开启了避障，它还会在移动前先问问周围的邻居"往哪走不会撞"，再决定最终速度。

### 1.2 四个系统组成的完整流水线

一个代理从"我想去某个地方"到"真的走到那里"，要经过 4 个系统：

```mermaid
flowchart LR
    A["① PathfindingRequestSystem<br/>收集请求 → 全局队列<br/>每帧限量创建操作 Entity"] --> B["② PathfindingSystem<br/>并行执行 A* 算法<br/>把路径点写入操作 Entity"]
    B --> C["③ AgentMovementSystem<br/>读取结果 → 复制路径到代理<br/>沿路径移动 + 避障"]
    C --> D["代理 Entity 的<br/>LocalTransform 被更新<br/>画面上的角色移动了"]
    C -.->|"目标移动时<br/>RequestGiven = false"| A
```

用生活化的比喻：

| 系统 | 生活比喻 |
|---|---|
| PathfindingRequestSystem | 前台接待：收集"我要去某地"的请求，排队，按处理能力一个一个叫号 |
| PathfindingSystem | 地图规划员：拿着地图（网格）算出一条路线，写好纸条 |
| AgentMovementSystem | 执行者：拿到纸条，按照路线一步一步走，同时避让路人 |

### 1.3 AgentMovementSystem 内部四大阶段

```mermaid
flowchart TD
    S["OnUpdate 每帧开始"] --> P0["准备工作<br/>更新 Lookup 缓存<br/>获取物理世界和网格参数"]
    P0 --> P1["阶段 1：路径结果同步 + 目标追踪<br/>把算好的路径复制到代理<br/>目标移动就重新寻路"]
    P1 --> P2{"有开启避障的代理吗？"}
    P2 -->|没有| END["释放资源，结束本帧"]
    P2 -->|有| P3["阶段 3：KD-Tree 建树 + 批量查邻居"]
    P3 --> P4["阶段 4：RVO/ORCA 避障移动"]
    P4 --> END

    P1 -.->|"同时"| P2A["阶段 2：无避障代理移动<br/>（没有 ASAvoidanceAgent 的代理）"]
    P2A -.-> END
```

> **重要概念**：阶段 2 和阶段 4 是**两条互斥的路线**。
> - 代理身上**没有** `ASAvoidanceAgent` 组件 → 走阶段 2（简单直线追点）
> - 代理身上**有** `ASAvoidanceAgent` 组件 → 走阶段 4（ORCA 避障）

---

## 2. 新手必备前置知识

如果下面这些概念你已经熟悉，可以跳到第 3 节。

### 2.1 ECS 三件套

| 概念 | 英文 | 通俗解释 |
|---|---|---|
| 实体 | Entity | 一个"身份 ID"，本身没有数据，只用来挂组件 |
| 组件 | Component (`IComponentData`) | 挂在实体上的"数据卡片"，比如速度、半径 |
| 缓冲组件 | Buffer (`IBufferElementData`) | 可以存一串数据的"列表卡片"，比如一串路径点 |
| 系统 | System (`ISystem`) | 每帧执行的"逻辑处理器"，批量处理符合要求的实体 |

> 传统 Unity 是" GameObject 上挂 MonoBehaviour 脚本"；ECS 是"Entity 上挂纯数据组件，System 统一处理"。
> 好处：同类数据紧密排列在内存里，可以多线程并行处理，速度快。

### 2.2 本系统用到的 ECS API

| API | 作用 | 类比 |
|---|---|---|
| `SystemAPI.Query<T>()` | 找出所有拥有指定组件的实体 | "把所有有某组件的实体挑出来" |
| `RefRW<T>` / `RefRO<T>` | 可写 / 只读地访问组件 | "拿笔改" / "只能看" |
| `WithAll<T>()` | 额外要求拥有某组件 | 筛选条件："必须也有 X" |
| `WithAbsent<T>()` | 要求**没有**某组件 | 筛选条件："必须没有 X" |
| `WithEntityAccess()` | 查询时顺便拿到 Entity ID | "把身份证号也给我" |
| `ComponentLookup<T>` | 通过 Entity 快速找到某个组件 | "按身份证号查档案" |
| `BufferLookup<T>` | 通过 Entity 快速找到某个缓冲 | "按身份证号查列表" |
| `EntityCommandBuffer (ECB)` | 延迟执行的结构性操作（创建/销毁实体） | "先记在本子上，帧末统一办理" |
| `NativeList<T>` / `NativeArray<T>` | 非托管内存容器，可被 Burst Job 使用 | "不归 GC 管的数组" |
| `Allocator.Temp` | 只活过当前帧（甚至更短）的临时内存 | "用完这一帧就扔" |
| `Allocator.TempJob` | 可以传给 Job 使用的临时内存 | "Job 也能用的临时内存" |
| `[BurstCompile]` | 用 Burst 编译器把 C# 编译成高性能原生代码 | "给代码开性能加速" |

### 2.3 坐标系约定：为什么避障只用 XZ 平面？

项目里代理在 3D 世界移动，但 `ASAgent` 的 Y 轴高度被固定为 `Height / 2`（代理中心离地高度）。
所以所有代理实际上都在同一个水平面上活动 → 避障计算可以**降维到 2D（XZ 平面）**，计算量大大减少。

`PathfindingUtility.V2FromV3(float3)` 就是做这个转换的：取 `.x` 和 `.z`，丢掉 `.y`。

```csharp
public static float2 V2FromV3(float3 _vector3)
{
    return new float2(_vector3.x, _vector3.z);
}
```

### 2.4 三个必须分清的 Entity

这是新手最容易混淆的地方：

| Entity 类型 | 生命周期 | 挂载的组件 | 作用 |
|---|---|---|---|
| **代理 Entity** | 长期存在 | `ASAgent`、`ASPathFollower`、`ASPathfindingRequester`、`LocalTransform`、`ASPathBufferComponent`、可选 `ASAvoidanceAgent` | 场景里真正移动的角色 |
| **寻路操作 Entity** | 临时，用完就删 | `ASPathfindingOperation`、`ASPathfindingResult`、`ASPathBufferComponent` | 一次寻路任务的"工单" |
| **Grid Entity** | 长期存在（单例） | `ASGrid`、`ASPathfindingParameters`、节点缓冲等 | 全局地图参数和委托队列 |

两者通过 `ASPathfindingRequester.RequestEntity` 这个"连接线"关联起来。

---

## 3. 涉及的数据结构（术语速查表）

全部来自 `ASAgent.cs`、`ASPathfindingOperation.cs`、`ASGrid.cs`、`Utility/ASLine.cs`。

### 3.1 代理自身参数：`ASAgent`

| 字段 | 含义 | 在系统里的用途 |
|---|---|---|
| `MaxSpeed` | 最大速度（单位/秒） | 理想速度大小、速度圆的半径 |
| `Radius` | 碰撞半径 | 判断是否到达路径点、ORCA 的碰撞半径 |
| `Height` | 代理高度 | 固定 Y = Height/2，射线起点高度 |
| `TurnSpeed` | 转向速度（度/秒） | 限制每帧旋转角度 |
| `NextTargetTouchDistance` | 中间路径点切换阈值；负值代表使用 `Grid.NodeSize` | 判断"够近了，换下一个点" |
| `IgnoreAvoidanceWhenDestReached` | 到达后是否从别人的邻居列表里剔除 | 阶段 3 过滤邻居用 |
| `StoppingDistance` | 终点停止距离 | 判断"已经到达目的地" |
| `CurrentVelocity` | 当前速度（每帧由系统更新） | ORCA 计算的输入、射线方向 |

### 3.2 路径跟随状态：`ASPathFollower`

| 字段 | 含义 |
|---|---|
| `PathAvailable` | 有可用路径吗？（寻路成功后置 true） |
| `TargetIndex` | 当前正在追踪路径缓冲区里的第几个点 |
| `DestinationReached` | 是否已经到达终点（到了就不再移动） |

### 3.3 寻路请求：`ASPathfindingRequester`

| 字段 | 含义 |
|---|---|
| `Destination` | 目标世界坐标 |
| `RequestGiven` | `false` = 有新请求，需要重新寻路；`true` = 已提交 |
| `RequestEntity` | 关联的临时寻路操作 Entity（不要手动设置） |

### 3.4 持续跟随：`ASConstantTargetFollower`

| 字段 | 含义 |
|---|---|
| `Target` | 要追踪的目标 Entity（必须有 `LocalTransform`） |
| `RecalculateOnStationary` | 目标不动时也重新寻路（性能开销大） |
| `TargetLastPosition` | 上一帧记录的目标位置，用于判断目标是否移动 |

### 3.5 避障组件：`ASAvoidanceAgent`

| 字段 | 含义 |
|---|---|
| `TimeHorizon` | 时间窗口（秒，推荐 2）：预测未来多久内会碰撞。越大越早避让 |

> **只要 Entity 上有这个组件，就会走 ORCA 路线；没有就走简单路线。** 这是阶段 2 / 阶段 4 的分流开关。

### 3.6 缓冲组件

| 组件 | 元素 | 说明 |
|---|---|---|
| `ASPathBufferComponent` | `float3 Point` | 有序路径点列表（起点 → 终点） |
| `ASAgentNeighboursBufferComponent` | `Entity Agent` | 邻居代理列表，由阶段 3 自动填充 |

### 3.7 寻路操作的"工单"三件套

- `ASPathfindingOperation`：`StartPoint` + `TargetPoint`（A* 的输入）
- `ASPathfindingResult`：`PathFound` + `FinishedSearch`（A* 的完成标志）
- `ASPathBufferComponent`：A* 算出的路径点（输出）

### 3.8 ORCA 约束线：`ASLine`

```csharp
public struct ASLine
{
    public float2 Direction; // 直线方向
    public float2 Point;     // 直线上一点
}
```

它表示一条**半平面约束**：合法速度必须在这条线的某一侧。
数学判定式：`cross(Direction, velocity - Point) >= 0`（叉积 ≥ 0，即在方向向量的左侧）。

### 3.9 网格单例：`ASGrid`（本系统用到的字段）

| 字段 | 用途 |
|---|---|
| `NodeSize` | `NextTargetTouchDistance < 0` 时的默认切换阈值 |
| `InaccessibleLMIndex` | 不可通行层的 LayerMask，用于物理射线检测 |
| `AvoidanceNeighbours` | 每个代理考虑的邻居数（K = 这个值 + 1） |

---

## 4. OnCreate 与 OnUpdate 开头：准备工作

### 4.1 OnCreate：创建组件查找缓存

```csharp
public void OnCreate(ref SystemState state)
{
    AllResults = state.GetComponentLookup<ASPathfindingResult>();
    AllPathPoints = state.GetBufferLookup<ASPathBufferComponent>();
    AllConstantFollowers = state.GetComponentLookup<ASConstantTargetFollower>();

    AllAgents = state.GetComponentLookup<ASAgent>();
    AllLocalTransforms = state.GetComponentLookup<LocalTransform>();
    AllPathFollowers = state.GetComponentLookup<ASPathFollower>();
    AllAgentsNeighbours = state.GetBufferLookup<ASAgentNeighboursBufferComponent>();
}
```

**知识点：为什么要缓存 Lookup？**
`ComponentLookup<T>` 像一个"按 Entity 查组件的字典"。创建它有成本，所以只在 `OnCreate` 创建一次，之后每帧复用。
但 ECS 的结构可能在帧间变化（组件被增删），所以每帧开头必须调用 `.Update(ref state)` 让缓存指向最新数据——这就是 `OnUpdate` 开头那 7 行做的事。

### 4.2 OnUpdate 开头：临时内存与单例获取

```csharp
EntityCommandBuffer ecb = new EntityCommandBuffer(Allocator.Temp);
NativeList<Entity> allAgents = new NativeList<Entity>(Allocator.Temp);
```

- `ecb`：用来延迟销毁寻路操作 Entity（结构性变更不能在某些遍历过程中直接做）。
- `allAgents`：记录本帧处理过的代理（本文件中其实只写不读，属于可清理的冗余代码）。

```csharp
EntityQueryBuilder builder = new EntityQueryBuilder(Allocator.Temp).WithAll<PhysicsWorldSingleton>();
EntityQuery singletonQuery = state.EntityManager.CreateEntityQuery(builder);
var physicsWorld = singletonQuery.GetSingleton<PhysicsWorldSingleton>().PhysicsWorld;

builder = new EntityQueryBuilder(Allocator.Temp).WithAll<ASGrid>();
EntityQuery gridQuery = state.EntityManager.CreateEntityQuery(builder);
var grid = gridQuery.GetSingleton<ASGrid>();

singletonQuery.Dispose();
gridQuery.Dispose();
```

**知识点：Singleton（单例组件）**
如果某个组件在整个世界里只有一个实体拥有，就可以用 `GetSingleton<T>()` 直接取，不用遍历查询。
- `PhysicsWorldSingleton`：Unity Physics 的物理世界，后面要用它发射射线检测墙。
- `ASGrid`：网格参数（节点大小、避障邻居数、不可通行层）。

> 注意：这里创建了两个 `EntityQuery` 又马上 `Dispose()`，这是比较老的写法；新版本 ECS 更推荐 `SystemAPI.GetSingleton<T>()`，代码更简洁。

---

## 5. 阶段 1：路径结果同步 + 目标追踪

对应源码第 89–160 行。这段遍历所有"有寻路请求组件"的代理，做两件事。

### 5.1 主查询

```csharp
foreach (var (pathfindingRequester, pathFollower, agentEntity) in SystemAPI
    .Query<RefRW<ASPathfindingRequester>, RefRW<ASPathFollower>>()
    .WithAll<ASPathBufferComponent>().WithEntityAccess())
```

筛选条件：有 `ASPathfindingRequester` + `ASPathFollower` + `ASPathBufferComponent` 的实体（也就是代理）。
`RefRW` 表示这两项都要改写。

### 5.2 1a：检查寻路是否完成，完成就"抄作业"

```csharp
if (pathfindingRequester.ValueRO.RequestEntity != Entity.Null &&
    SystemAPI.Exists(pathfindingRequester.ValueRO.RequestEntity))
{
    ASPathfindingResult reqResult = AllResults[pathfindingRequester.ValueRO.RequestEntity];

    if (reqResult.FinishedSearch)
    {
        if (reqResult.PathFound)
        {
            DynamicBuffer<ASPathBufferComponent> reqPathPoints = AllPathPoints[...];
            DynamicBuffer<ASPathBufferComponent> agentPathPoints = state.EntityManager.GetBuffer<...>(agentEntity);

            pathFollower.ValueRW.PathAvailable = true;
            pathFollower.ValueRW.TargetIndex = 0;
            pathFollower.ValueRW.DestinationReached = false;

            agentPathPoints.Clear();
            for (int i = 0; i < reqPathPoints.Length; i++)
            {
                agentPathPoints.Add(new ASPathBufferComponent() { Point = reqPathPoints[i].Point });
            }
        }

        ecb.DestroyEntity(pathfindingRequester.ValueRO.RequestEntity);
    }
}
```

**逐句解读：**

1. `RequestEntity != Entity.Null && SystemAPI.Exists(...)`：先确认这个"工单 Entity"存在。（可能已经被别的逻辑删了，必须防御。）
2. `reqResult.FinishedSearch`：A* 系统还没算完就跳过，**这是异步协作的关键握手信号**。
3. `reqResult.PathFound`：即使目标不可达，`PathfindingSystem` 也会把"最接近目标的路径"标记为 `PathFound = true`，所以这里一般都能拿到路径。
4. **复制路径**：把工单 Entity 的 `ASPathBufferComponent` 里的点，一个一个复制到代理自己的同名缓冲里。为什么不直接共用？因为工单马上要被销毁，而且多个系统可能同时读写，复制最安全。
5. **重置跟随状态**：`PathAvailable = true`、`TargetIndex = 0`（从第一个点开始追）、`DestinationReached = false`（重新激活移动）。
6. `ecb.DestroyEntity(...)`：工单用完即删，**通过 ECB 延迟销毁**，避免在当前遍历中直接改世界结构引发错误。

**知识点：为什么路径要"复制"？**
这是典型的**生产者-消费者模式**：
- 生产者（PathfindingSystem）写临时工单；
- 消费者（AgentMovementSystem）读完后复制走并销毁工单；
- 两者通过 `FinishedSearch` 标志同步，不需要锁。

### 5.3 1b：持续追踪移动目标

```csharp
if (AllConstantFollowers.HasComponent(agentEntity))
{
    ASConstantTargetFollower constantTargetFollower = AllConstantFollowers[agentEntity];

    if (constantTargetFollower.Target != Entity.Null &&
        SystemAPI.Exists(constantTargetFollower.Target))
    {
        if (AllLocalTransforms.HasComponent(constantTargetFollower.Target))
        {
            if (constantTargetFollower.RecalculateOnStationary)
            {
                // 每帧都重新寻路
                pathfindingRequester.ValueRW.RequestGiven = false;
                pathfindingRequester.ValueRW.Destination = AllLocalTransforms[...].Position;
                constantTargetFollower.TargetLastPosition = ...;
                AllConstantFollowers[agentEntity] = constantTargetFollower;
            }
            else
            {
                // 目标移动超过阈值才重新寻路
                if (math.distancesq(AllLocalTransforms[...].Position,
                    constantTargetFollower.TargetLastPosition) > 0.01f)
                {
                    pathfindingRequester.ValueRW.RequestGiven = false;
                    pathfindingRequester.ValueRW.Destination = ...;
                    constantTargetFollower.TargetLastPosition = ...;
                    AllConstantFollowers[agentEntity] = constantTargetFollower;
                }
            }
        }
    }
}
```

**核心逻辑：如何触发一次新寻路？**
把 `RequestGiven` 设为 `false`。这是全项目统一的"触发器"约定——`PathfindingRequestSystem` 看到 `false` 就会把这个请求塞进队列（然后改回 `true`）。

**两种模式：**

| 模式 | 条件 | 行为 |
|---|---|---|
| `RecalculateOnStationary = true` | 无条件 | 每帧都重新规划，即使目标一动不动。性能开销大，适合地形频繁变化的场景 |
| `RecalculateOnStationary = false`（推荐） | 目标位置变化超过阈值 | 只有目标真的移动了才重新规划 |

**知识点：为什么用 `distancesq` 而不是 `distance`？**
- `math.distancesq` 返回**距离的平方**，这里阈值 `0.01f` 相当于实际距离 `0.1` 单位（`0.1² = 0.01`）。
- 平方比较**避免了开平方运算**，性能更好；比较结果等价（因为平方函数在正数区间单调）。
- 这是游戏开发里非常常见的性能优化技巧。

**知识点：修改 struct 组件为什么要写回？**
`ASConstantTargetFollower` 是值类型（struct）。从 Lookup 里取出来的是**副本**，改完必须 `AllConstantFollowers[agentEntity] = constantTargetFollower;` 写回才生效。
而用 `RefRW<T>` 拿到的引用则可以直接改（编译器帮你写回）。

---

## 6. 阶段 2：无避障代理的移动

对应源码第 165–250 行。这批代理只用 A* 路径，不考虑其他代理。

### 6.1 查询条件

```csharp
foreach (var (agent, pathFollower, agentTransform, pathRequester, agentEntity) in SystemAPI
    .Query<RefRW<ASAgent>, RefRW<ASPathFollower>, RefRW<LocalTransform>, RefRO<ASPathfindingRequester>>()
    .WithAll<ASPathBufferComponent>().WithAbsent<ASAvoidanceAgent>().WithEntityAccess())
{
    if (!pathFollower.ValueRO.PathAvailable || pathFollower.ValueRO.DestinationReached) continue;
```

- `WithAbsent<ASAvoidanceAgent>()`：**没有**避障组件的代理才进来。
- 第一行是"闸门"：没有可用路径、或者已经到达终点，直接跳过。

### 6.2 Y 轴锁定

```csharp
if (math.abs(agentTransform.ValueRO.Position.y - agent.ValueRO.Height / 2) > 0.001f)
{
    agentTransform.ValueRW.Position.y = agent.ValueRO.Height / 2;
}
```

强制把代理放在 `Height/2` 的高度上，避免物理或复制过程中产生的 Y 轴漂移。因为避障是 2D 的，所有代理必须在同一水平面。

### 6.3 路径点切换逻辑

```csharp
float3 currentPoint = agentPath[pathFollower.ValueRO.TargetIndex].Point;
currentPoint.y = agent.ValueRO.Height / 2;   // 比较时忽略高度差

if (pathFollower.ValueRO.TargetIndex != agentPath.Length - 1)
{
    // 还不是最后一个点
    float nextTouchDistance = agent.ValueRO.NextTargetTouchDistance < 0
        ? grid.NodeSize
        : agent.ValueRO.NextTargetTouchDistance;

    if (math.distance(currentPoint, agentTransform.ValueRO.Position) < agent.ValueRO.Radius + nextTouchDistance)
    {
        pathFollower.ValueRW.TargetIndex++;
    }
}
else
{
    // 最后一个点
    if (math.distance(currentPoint, agentTransform.ValueRO.Position) < agent.ValueRO.Radius + agent.ValueRO.StoppingDistance)
    {
        pathFollower.ValueRW.TargetIndex++;
    }
}
```

**为什么要区分"中间点"和"最后一个点"？**

```mermaid
flowchart LR
    S["起点"] --> A["路径点 1<br/>距离 < Radius + NextTargetTouchDistance<br/>就切换到下一个"]
    A --> B["路径点 2<br/>同上"]
    B --> C["终点<br/>距离 < Radius + StoppingDistance<br/>才认为到达"]
```

- **中间点**：允许"提前拐弯"，不用精确走到网格中心。`NextTargetTouchDistance` 通常设为 `NodeSize`，让代理在接近格子时就切下一个点，移动更平滑、不卡顿。
- **终点**：要精确一些，用 `StoppingDistance`（通常更小），避免离目标还老远就停下。

> 判定距离 = `代理半径 + 阈值`：因为比较的是代理**中心**到点的距离，减去自身半径才是"边缘触碰"的概念。

### 6.4 到达终点的两道检查

```csharp
// 检查 1：索引越界
if (pathFollower.ValueRO.TargetIndex > agentPath.Length - 1)
{
    pathFollower.ValueRW.DestinationReached = true;
    continue;
}

// 检查 2：是否已经足够接近最终目的地
float3 finalDestinationPoint = pathRequester.ValueRO.Destination;
finalDestinationPoint.y = agent.ValueRO.Height / 2;
if (math.distance(finalDestinationPoint, agentTransform.ValueRO.Position) <
    agent.ValueRO.Radius + agent.ValueRO.StoppingDistance)
{
    pathFollower.ValueRW.DestinationReached = true;
    continue;
}
```

两道保险：
- 第一道：路径点全都追完了（`TargetIndex` 超过数组末尾）。
- 第二道：即使路径没走完，但代理已经离最终目标足够近了（比如寻路返回的是"最近可达点"路径），也算到达。

### 6.5 计算速度与移动

```csharp
float3 destination = agentPath[pathFollower.ValueRO.TargetIndex].Point;
destination.y = agent.ValueRO.Height / 2;
float3 destinationDir = math.normalize(destination - agentTransform.ValueRO.Position);
agent.ValueRW.CurrentVelocity = destinationDir * agent.ValueRO.MaxSpeed;
```

**知识点：`normalize` 是什么？**
把向量变成长度为 1 的"纯方向"。`destination - position` 是"指向目标的箭头"，长度不确定；归一化后乘以 `MaxSpeed`，就得到"以最大速度朝目标前进"的速度向量。

```csharp
var collFilter = new CollisionFilter()
{
    BelongsTo = ~0u,
    CollidesWith = (uint)grid.InaccessibleLMIndex,
    GroupIndex = 0
};

// 无障碍：更新位置
agentTransform.ValueRW.Position += agent.ValueRW.CurrentVelocity * SystemAPI.Time.DeltaTime;
```

**注意**：代码里创建了 `collFilter` 但**没有真的发射射线**就更新了位置（类注释说的"物理射线防止穿越障碍物"在这个分支里并未实现）。详见第 12 节。

**知识点：`DeltaTime` 为什么必须乘？**
速度单位是"单位/秒"，`DeltaTime` 是"这一帧经过了多少秒"。相乘得到"这一帧应该走多远"。不乘的话，帧率越高走得越快。

### 6.6 平滑转向

```csharp
quaternion destRot = quaternion.LookRotationSafe(destinationDir, agentTransform.ValueRO.Up());
float ang = math.angle(destRot, agentTransform.ValueRW.Rotation);

if (math.abs(ang) > 0.01f)
{
    float angStep = math.min(ang, math.radians(SystemAPI.Time.DeltaTime * agent.ValueRO.TurnSpeed));
    agentTransform.ValueRW.Rotation = math.slerp(agentTransform.ValueRW.Rotation, destRot, angStep / ang);
}
```

**知识点：四元数（quaternion）与平滑旋转**
- `quaternion` 是表示 3D 旋转的数学工具，避免欧拉角的"万向锁"问题。
- `LookRotationSafe(forward, up)`：生成一个"朝向 forward 方向"的旋转。
- `math.angle(a, b)`：算出两个旋转之间还差多少弧度。
- `TurnSpeed` 配置的是**度/秒**，`math.radians` 把它转成**弧度/秒**再乘 `DeltaTime`，得到这一帧最多能转多少弧度。
- `math.slerp(a, b, t)`：球面线性插值，在 a 和 b 之间平滑过渡（不是瞬间跳转）。
- `angStep / ang`：插值的比例（0~1）。如果这一帧最多只能转一半，就只插值一半。

**一句话效果**：角色会像真实物体一样"逐渐转身"，而不是瞬间面向目标。

---

## 7. 阶段 3：KD-Tree 构建与邻居查询

对应源码第 255–313 行。**只有存在避障代理时才执行**。

### 7.1 提前退出

```csharp
int kNeighbours = grid.AvoidanceNeighbours + 1; // +1 因为 KNN 结果包含自己
NativeList<float3> avoidanceAgentsPositions = new NativeList<float3>(0, Allocator.TempJob);

EntityQuery avoidanceAgents = new EntityQueryBuilder(Allocator.Temp)
    .WithAll<LocalTransform, ASAvoidanceAgent>()
    .Build(ref state);

if (avoidanceAgents.IsEmpty)
{
    avoidanceAgentsPositions.Dispose();
    ecb.Playback(state.EntityManager);
    ecb.Dispose();
    allAgents.Dispose();
    return; // 没有任何避障代理，KNN 和 ORCA 全部跳过
}
```

- `kNeighbours = AvoidanceNeighbours + 1`：KNN 查询会把自己也算作最近的邻居之一，所以多要一个。
- 如果没有避障代理，直接释放资源返回——**这是重要的性能优化**，单代理场景不做无用的 KD-Tree 计算。

### 7.2 收集位置 + 构建 KD-Tree

```csharp
NativeArray<Entity> avAgEnts = avoidanceAgents.ToEntityArray(Allocator.Temp);
for (int i = 0; i < avAgEnts.Length; i++)
{
    avoidanceAgentsPositions.Add(AllLocalTransforms[avAgEnts[i]].Position);
}

var results = new NativeArray<int>(avoidanceAgentsPositions.Length * kNeighbours, Allocator.TempJob);
var knnContainer = new KnnContainer(avoidanceAgentsPositions.AsArray(), false, Allocator.TempJob);

var rebuildJob = new KnnRebuildJob(knnContainer);
rebuildJob.Schedule().Complete(); // 构建 KD-Tree
```

**知识点：什么是 KD-Tree？**
KD-Tree（K-Dimensional Tree，多维二叉搜索树）是一种**空间索引数据结构**。
- 没有它：要找最近的邻居，得把其他所有代理都算一遍距离 → O(n²)，1000 个代理就是 100 万次计算。
- 有了它：像查字典一样逐层比较坐标，快速缩小范围 → 平均 O(n log n)。

每帧代理位置都在变，所以 KD-Tree 必须**每帧重建**。`KnnContainer` 构造时传 `false` 表示"先别建"，然后用 `KnnRebuildJob` 在 Job 线程里构建，`.Complete()` 等待完成。

`results` 是一维扁平数组，布局为：`results[i * kNeighbours + j]` = 第 i 个代理的第 j 个邻居在 `avAgEnts` 中的索引。

### 7.3 批量并行查询

```csharp
var batchQueryJob = new QueryKNearestBatchJob(knnContainer, avoidanceAgentsPositions.AsArray(), results);
batchQueryJob.ScheduleBatch(avoidanceAgentsPositions.Length, avoidanceAgentsPositions.Length / 32).Complete();
```

- `IJobParallelForBatch`：Unity Job System 的并行批量 Job，把 N 个查询点分给多个线程同时算。
- `ScheduleBatch(总数, 每批数量)`：每批 32 个（`Length / 32`）比较合理。
- `.Complete()`：等所有线程算完才继续（同步点）。

### 7.4 结果写入邻居缓冲（两重过滤）

```csharp
for (int i = 0; i < avAgEnts.Length; i++)
{
    Entity e = avAgEnts[i];
    DynamicBuffer<ASAgentNeighboursBufferComponent> neighbours = AllAgentsNeighbours[e];
    neighbours.Clear();

    int n = math.min(kNeighbours, avAgEnts.Length);

    for (int j = 0; j < n; j++)
    {
        Entity otherEntity = avAgEnts[results[i * kNeighbours + j]];

        if (e != otherEntity) // 过滤 1：排除自己
        {
            if (!(AllPathFollowers[otherEntity].DestinationReached &&
                  AllAgents[otherEntity].IgnoreAvoidanceWhenDestReached))
            {
                neighbours.Add(new ASAgentNeighboursBufferComponent() { Agent = otherEntity });
            }
        }
    }
}
```

两重过滤：

1. **排除自身**：KNN 结果里最近的点一般是自己，避障时当然不用避让自己。
2. **排除"已到达且配置忽略"的静止代理**：如果对方已经到终点且设置了 `IgnoreAvoidanceWhenDestReached = true`，就不再把它当障碍。
   - 这是重要的性能优化：拥挤场景里很多代理到达后停着不动，让它们从别人的避障计算中消失，能显著减少计算量。
   - 对应 Demo `COASpawnerSystem` 里就设置了这个标志。

**边界处理**：`n = math.min(kNeighbours, avAgEnts.Length)`——如果全场代理数比 K 还小，就不可能查到 K 个邻居，取实际数量避免越界。

---

## 8. 阶段 4：RVO / ORCA 避障移动（核心）

对应源码第 318–438 行（`CalculateFinalVelocity` 在第 512–611 行）。

### 8.1 前半段：和阶段 2 几乎一样

```csharp
foreach (var (agent, pathFollower, agentAvoidance, agentTransform, pathRequester, agentEntity) in SystemAPI
    .Query<RefRW<ASAgent>, RefRW<ASPathFollower>, RefRW<ASAvoidanceAgent>, RefRW<LocalTransform>, RefRO<ASPathfindingRequester>>()
    .WithAll<ASPathBufferComponent>().WithEntityAccess())
```

- 查询条件多了 `ASAvoidanceAgent`，所以**只有开避障的代理进来**（和阶段 2 互斥）。
- Y 轴锁定、路径点切换、终点判断与阶段 2 基本相同，只有一个细微差异：
  - 阶段 2 最后一个点用 `Radius + StoppingDistance`
  - 阶段 4 最后一个点只用 `Radius`（见源码第 350 行）
  - 这是两个分支的一个小不一致，属于实现细节差异。

### 8.2 理想速度：先不管避障，我要往哪走

```csharp
float3 destination = agentPath[pathFollower.ValueRO.TargetIndex].Point;
destination.y = agent.ValueRO.Height / 2;

float2 newVelocity = float2.zero;
NativeList<ASLine> orcaLines = new NativeList<ASLine>(Allocator.Temp);

float2 optVel = PathfindingUtility.V2FromV3(math.normalize((destination - agentTransform.ValueRO.Position)));
```

`optVel` 是"朝向当前路径点的单位方向向量"（2D）。后面线性规划会把它乘以 `MaxSpeed`，作为**最想要的速度**（ideal velocity）。

### 8.3 调用 ORCA 核心计算

```csharp
CalculateFinalVelocity(orcaLines, agent.ValueRW, agentAvoidance.ValueRW, agentTransform.ValueRW,
    destination, agentNeighbours, SystemAPI.Time.DeltaTime, optVel, ref newVelocity);

float3 newVel3 = new float3(newVelocity.x, 0, newVelocity.y);
float3 destinationDir = math.normalize(newVel3);
```

把 2D 结果转回 3D（XZ 平面，Y=0），并算出朝向用于旋转。

### 8.4 物理射线防穿墙

```csharp
var collFilter = new CollisionFilter()
{
    BelongsTo = ~0u,
    CollidesWith = (uint)grid.InaccessibleLMIndex, // 只检测不可通行层
    GroupIndex = 0
};

bool obsAhead = false;

if (math.length(agent.ValueRO.CurrentVelocity) > 0)
{
    for (int i = 0; i < 1; i++)
    {
        float3 offset = agentTransform.ValueRW.Right() * (agent.ValueRO.Radius * 0.0f);
        float3 currentOffset = -offset + (i * offset);

        obsAhead = physicsWorld.CastRay(new RaycastInput()
        {
            Start = agentTransform.ValueRO.Position - (agentTransform.ValueRO.Up() * agent.ValueRO.Height) + currentOffset,
            End = agentTransform.ValueRO.Position - (agentTransform.ValueRO.Up() * agent.ValueRO.Height)
                  + (math.normalize(agent.ValueRW.CurrentVelocity) * agent.ValueRO.Radius) + currentOffset,
            Filter = collFilter
        });

        if (obsAhead) break;
    }
}

if (obsAhead)
{
    newVel3 = float3.zero; // 前方有障碍物，停下
}
else
{
    // 平滑旋转（同阶段 2）
}
```

**射线检测做了什么？**
从代理脚下（位置减去 Height）沿着**当前速度方向**发射一条长度为 `Radius` 的射线，只检测"不可通行层"。如果打中了墙，就把速度清零，防止穿墙。

**知识点：射线检测（Raycast）**
想象从眼睛射出一条激光，看它会不会先打到墙。Unity Physics 的 `CastRay` 返回 `true` 表示打中了。
`CollisionFilter.CollidesWith = grid.InaccessibleLMIndex` 表示"只关心不可通行的碰撞层"，不检测其他代理。

**注意**：
- 射线用的是 `CurrentVelocity`（上一帧的速度），不是刚算出的 `newVelocity`，所以检测方向**滞后一帧**。
- 循环 `for (i = 0; i < 1; i++)` 且 offset 乘了 `0.0f`，实际上只发射**一条正前方射线**（代码留有多条射线的扩展位但没启用）。

### 8.5 最终更新

```csharp
agentTransform.ValueRW.Position += newVel3 * SystemAPI.Time.DeltaTime;
agent.ValueRW.CurrentVelocity = newVel3;
orcaLines.Dispose();
```

位置更新 + 记录本帧真实速度（供下一帧 ORCA 使用）。`orcaLines` 是临时 NativeList，必须 `Dispose()`。

---

### 8.6 深入：`CalculateFinalVelocity`——ORCA 怎么算出安全速度？

这是整个系统最复杂的部分（源码第 512–611 行）。我们分三层理解。

#### 第一层：生活直觉

> 想象你在走廊里迎面走来一个人。如果你俩都往左让，还是会撞上；都往右让，也会撞。
> **ORCA 的思想是：双方各让一半，并且各自选一个"离自己原本目标最近"的避让方案。**
> 这样不需要 communication（互相说话），只靠观察对方速度就能自动协调。

ORCA 全称 **Optimal Reciprocal Collision Avoidance**（最优互惠碰撞避免）：
- **Optimal**：在满足所有避让约束的速度里，选最接近"理想速度"的那个。
- **Reciprocal**：互惠——避让责任对半分（`0.5f * u`）。
- **Collision Avoidance**：在 `TimeHorizon` 时间窗口内不会撞。

#### 第二层：为每个邻居生成一条 ASLine（约束线）

```csharp
int numObstLines = _orcaLines.Length;
float invTimeHorizon = 1.0f / _avoidanceAgent.TimeHorizon;

for (int i = 0; i < _agentNeighbours.Length; ++i)
{
    Entity otherAgentEntity = _agentNeighbours[i].Agent;

    float2 relativePosition = V2FromV3(AllLocalTransforms[other].Position)
                            - V2FromV3(_agentLocalTrasnfrom.Position);
    float2 relativeVelocity = V2FromV3(_agent.CurrentVelocity)
                            - V2FromV3(AllAgents[other].CurrentVelocity);

    float distSq = math.pow(math.length(relativePosition), 2);
    float combinedRadius = _agent.Radius + AllAgents[other].Radius;
    float combinedRadiusSq = math.pow(combinedRadius, 2);
```

- `relativePosition`：从"我"指向"对方"的箭头（相对位置）。
- `relativeVelocity`：我的速度减对方速度（**相对速度**）。判断会不会撞，关键看相对速度。
- `combinedRadius`：两个人的半径之和——如果中心距离小于这个值，说明**已经重叠（撞上了）**。

**(A) 还没重叠：`distSq > combinedRadiusSq`**

```csharp
float2 w = relativeVelocity - invTimeHorizon * relativePosition;
float wLengthSq = math.pow(math.length(w), 2);
float dotProduct1 = math.dot(w, relativePosition);

if (dotProduct1 < 0.0f && math.pow(dotProduct1, 2) > combinedRadiusSq * wLengthSq)
{
    // w 指向截锥的圆底：沿圆弧法线方向逃逸
    float wLength = math.sqrt(wLengthSq);
    float2 unitW = w / wLength;
    line.Direction = new float2(unitW.y, -unitW.x);
    u = (combinedRadius * invTimeHorizon - wLength) * unitW;
}
else
{
    // w 在截锥腿外：沿截锥腿切线方向逃逸
    float leg = math.sqrt(distSq - combinedRadiusSq);
    if (math.determinant(new float2x2(relativePosition, w)) > 0.0f)
        line.Direction = ...; // 左腿
    else
        line.Direction = ...; // 右腿
    float dotProduct2 = math.dot(relativeVelocity, line.Direction);
    u = dotProduct2 * line.Direction - relativeVelocity;
}
```

**知识点：速度障碍（Velocity Obstacle）与"截锥"**
- 把对方的当前位置想象成一个圆，把这个圆沿相对速度方向"拉伸" `timeHorizon` 秒，得到一个**截头圆锥（truncated cone）**。
- 只要"相对速度向量"落在这个锥里，未来 `timeHorizon` 秒内就会撞上。
- 约束线的作用：把速度**推到锥外**。上面的代码就是在计算"最短推出向量 `u`"和"约束线方向 `line.Direction`"。
- 判断落在锥的哪一侧，用的是**叉积/行列式（`math.determinant`）的符号**——这是 2D 几何里判断"在左边还是右边"的标准技巧。

**(B) 已经重叠：`distSq <= combinedRadiusSq`**

```csharp
float invTimeStep = 1.0f / deltaTime;
float2 w = relativeVelocity - invTimeStep * relativePosition;
float2 unitW = w / wLength;
line.Direction = new float2(unitW.y, -unitW.x);
u = (combinedRadius * invTimeStep - wLength) * unitW;
```

用**当前帧时间** `deltaTime` 代替 `timeHorizon`——因为已经贴上了，必须立刻分开，不能再等 2 秒。

**(C) 生成 ORCA 线（互惠核心）**

```csharp
line.Point = PathfindingUtility.V2FromV3(_agent.CurrentVelocity) + 0.5f * u;
_orcaLines.Add(line);
```

- `line.Point = 当前速度 + 一半的修正量 u`：这就是"互惠"——责任对半分，我只负责挪一半，另一半指望对方挪。
- `line.Direction`：垂直于 `u`，构成半平面的边界。
- 所有邻居的线都存在 `_orcaLines` 里，接下来统一求解。

#### 第三层：线性规划——在所有约束下找最优速度

```csharp
int lineFail = FindSubOptimalPath(_orcaLines, _agent.MaxSpeed, _optimalVel * _agent.MaxSpeed, false, ref _newVelocity);

if (lineFail < _orcaLines.Length)
{
    FindSubOptimalPathWithLines(_orcaLines, numObstLines, lineFail, _agent.MaxSpeed, ref _newVelocity);
}
```

**知识点：什么是线性规划？**
在一组"线性不等式约束"（这里就是每条 ASLine 的半平面）下，找一个让目标函数（离理想速度最近）最优的点。
本项目用的是 RVO2 论文里的经典**增量式 2D 线性规划**（O(n²)），分两阶段：

**阶段 A：`FindSubOptimalPath`（源码第 706–737 行）**

```csharp
// 初始候选 = 理想速度（超出速度圆就截断到圆上）
if (directionOpt) result = optVelocity * radius;
else if (pow(length(optVelocity), 2) > pow(radius, 2))
    result = normalize(optVelocity) * radius;
else result = optVelocity;

// 逐条检查约束
for (int i = 0; i < lines.Length; ++i)
{
    if (math.determinant(new float2x2(lines[i].Direction, lines[i].Point - result)) > 0.0f)
    {
        // result 违反了这条约束 → 在这条线上重新求最优点
        float2 tempResult = result;
        if (!FindOptimalPath(lines, i, radius, optVelocity, directionOpt, ref result))
        {
            result = tempResult;  // 无解，恢复
            return i;             // 返回第几条线失败
        }
    }
}
return lines.Length; // 全部满足
```

- "速度圆"：以原点为圆心、半径 = `MaxSpeed` 的圆，表示所有物理上可达的速度。
- 叉积 > 0 表示当前速度在约束线的**错误一侧**（会撞）。
- 逐条修正：每违反一条，就调用 `FindOptimalPath` 把速度拉回这条线上，同时检查是否满足之前所有约束。

**`FindOptimalPath`（源码第 621–694 行）做了什么？**

1. 把当前约束线和速度圆求交，得到合法参数区间 `[tLeft, tRight]`：
   ```csharp
   float discriminant = pow(dotProduct, 2) + pow(radius, 2) - pow(length(lines[lineNo].Point), 2);
   if (discriminant < 0.0f) return false; // 线和圆不相交，无解
   tLeft = -dotProduct - sqrtDiscriminant;
   tRight = -dotProduct + sqrtDiscriminant;
   ```
2. 遍历之前的每条线，用两条线的交点不断缩小 `[tLeft, tRight]`（半平面的交集）。
   - `math.determinant` 接近 0 表示两线平行，需特殊处理。
   - 如果 `tLeft > tRight`，说明约束互相矛盾 → 返回 `false`。
3. 在区间内选最优点：把理想速度投影到线上，再 `clamp` 到 `[tLeft, tRight]`。

**阶段 B：`FindSubOptimalPathWithLines`（源码第 749–811 行）——处理"无解"的兜底**

当所有约束无法同时满足（比如被一群代理围住），第一阶段返回失败线索引。第二阶段：
- 对每条严重违反的约束线，把之前的所有约束**投影**到这条线上；
- 用"方向优化模式"（`directionOpt = true`，速度大小固定为 `MaxSpeed`，只优化方向）重新求解；
- 得到一个"违反程度最小"的次优速度——相当于"实在过不去，就选一个最不糟糕的挤出去方向"。

**图示总结：**

```mermaid
flowchart TD
    A["理想速度<br/>（朝目标全速前进）"] --> B{"在速度圆内？"}
    B -->|否| C["截断到圆边界"]
    B -->|是| D["作为初始速度"]
    C --> E["逐条检查 ORCA 约束线"]
    D --> E
    E -->|"违反"| F["FindOptimalPath<br/>把速度拉回线上<br/>并检查之前所有约束"]
    F -->|"有解"| E
    F -->|"无解"| G["FindSubOptimalPathWithLines<br/>投影约束，求违反最少的次优速度"]
    E -->|"全部满足"| H["输出最终速度"]
    G --> H
```

---

## 9. 辅助函数说明

这三个函数不在主流程的关键路径上，但了解它们有助于完整理解文件。

### 9.1 `LineInsideCircle`（第 453–480 行）

检测"线段是否与圆相交"：
1. 先检查线段的两个端点是否在圆内；
2. 否则用二次方程 `a·x² + b·x + c = 0` 的判别式 `d = b² - 4ac` 判断线段与圆是否相交。

**当前未被主流程使用**（源码注释也写明是"ORCA 调试用"），可以理解为工具函数。

**知识点：判别式判断相交**
把线段参数化为 `P + t·D (0≤t≤1)`，代入圆的方程，得到关于 `t` 的二次方程。判别式 < 0 → 不相交；有实根且根在 [0,1] 内 → 相交。

### 9.2 `RotateFloat2`（第 485–489 行）

标准 2D 旋转矩阵：

```
x' = x·cosθ - y·sinθ
y' = x·sinθ + y·cosθ
```

用于 ORCA 里计算切线方向，当前主要作为备用工具函数。

### 9.3 主流程末尾的资源释放（第 440–447 行）

```csharp
results.Dispose();
avoidanceAgentsPositions.Dispose();
avAgEnts.Dispose();
knnContainer.Dispose();
ecb.Playback(state.EntityManager);
ecb.Dispose();
allAgents.Dispose();
```

**知识点：非托管内存必须手动释放**
`NativeArray` / `NativeList` / `KnnContainer` 用的是非托管内存，不受 GC 管理。忘记 `Dispose()` 会导致**内存泄漏**，长时间运行会越来越卡甚至崩溃。这是 DOTS 开发的头号注意事项。
`ecb.Playback(...)` 把之前记录的延迟操作（销毁工单 Entity）真正执行。

---

## 10. 知识点专题讲解

### 10.1 为什么寻路和移动要拆成不同系统？

1. **A* 很贵**：一张大地图上跑 A* 可能需要几毫秒，不可能让每个代理每帧都算。
2. **时间分片**：`PathfindingRequestSystem` 用 `MaxPathfindingOpsPerFrame` 限制每帧最多处理几个请求，把开销摊到多帧。
3. **异步流水线**：AgentMovementSystem 只负责"路径好了就拿走"，不用管路径怎么算的。
4. **并行**：寻路本身用 `IJobParallelFor` 并行；移动系统里的 KNN 也用并行 Job。

> 这种"请求 → 处理 → 消费"的异步架构是游戏 AI 系统的经典模式。

### 10.2 为什么避障用相对速度而不是绝对速度？

两辆车在高速上同向行驶，速度都是 100km/h——绝对速度都很大，但相对速度是 0，不会相撞。
**碰撞取决于"彼此接近的速度"**，所以 ORCA 全程用 `relativeVelocity = myVel - otherVel`。

### 10.3 `TimeHorizon` 的直觉

- 值越大 → 看得越远 → 越早开始绕路 → 避让动作更平滑，但可能绕得没必要。
- 值越小 → 临到跟前才躲 → 动作急促，容易"抖"。
- 推荐 2 秒：大约是人走路时观察前方路况的时间尺度。

### 10.4 为什么可达路径的终点还要追加一个精确点？

在 `PathfindingSystem.RetracePath` 里，路径点来自网格中心；最后会额外追加 `operation.TargetPoint`（精确世界坐标）。
这样代理最终会走到玩家真正点击的位置，而不是停在所在格子的中心。阶段 2/4 的"最终目的地检查"也是用 `pathRequester.Destination` 而非路径最后一点，逻辑一致。

### 10.5 叉积（determinant）在几何里的作用

`math.determinant(new float2x2(a, b))` 计算二维向量 a 和 b 的叉积：
- 结果 > 0：b 在 a 的**逆时针方向（左侧）**
- 结果 < 0：b 在 a 的**右侧**
- 结果 ≈ 0：两者平行

ORCA 中用它判断：
- 相对速度落在截锥的哪条腿外（左腿 / 右腿）
- 当前速度是否违反约束（在半平面的错误侧）
- 两条约束线是否平行

### 10.6 为什么 Y 轴要反复锁定到 `Height/2`？

ORCA 把所有代理投影到 XZ 平面计算，隐含假设"大家都在同一高度"。
如果 Y 值漂移（例如物理系统推挤），2D 避障仍然有效，但 3D 画面会出现代理高低不一、射线起点错误等问题。所以每帧强制归位。

---

## 11. 参数调优速查表

| 参数 | 所在组件 | 推荐值 | 调大的效果 | 调小的效果 |
|---|---|---|---|---|
| `MaxSpeed` | ASAgent | 按游戏需求 | 走得快，但避障更急促 | 走得慢，避障更从容 |
| `Radius` | ASAgent | 与模型匹配 | 更早避让、更难通过窄路 | 容易"贴脸"甚至穿模 |
| `Height` | ASAgent | 模型高度 | — | — |
| `TurnSpeed` | ASAgent | 360~720 度/秒 | 转身快，可能显得生硬 | 转身慢，转弯半径大 |
| `NextTargetTouchDistance` | ASAgent | `Grid.NodeSize`（填负值自动用） | 更早切点，路径更平滑但会"切角" | 更贴近网格中心走，可能卡顿 |
| `StoppingDistance` | ASAgent | 0.1~0.5 | 提前停下，误差大 | 更精确到位，可能反复微动 |
| `IgnoreAvoidanceWhenDestReached` | ASAgent | 拥挤场景设 true | — | 静止代理也参与避障，开销大 |
| `TimeHorizon` | ASAvoidanceAgent | 2 秒 | 早避让，路线平滑但绕远 | 晚避让，动作急促甚至抖动 |
| `AvoidanceNeighbours` | ASGrid | 4~10 | 避障更准，CPU 开销更大 | 开销小，但可能漏掉邻居 |
| `MaxPathfindingOpsPerFrame` | ASPathfindingParameters | 按帧预算调 | 寻路吞吐高，单帧卡顿风险 | 请求排队，响应变慢 |
| `RecalculateOnStationary` | ASConstantTargetFollower | false | 每帧重算，只适合地形常变 | 目标不动时不重算，省性能 |

---

## 12. 代码中的细节、坑与改进建议

以下是阅读代码时值得注意的地方（有些是"历史遗留"，不影响当前运行，但理解它们能避免踩坑）：

### 12.1 阶段 2 的射线检测实际未生效

阶段 2 创建了 `CollisionFilter collFilter`（第 229–234 行），但随后直接更新位置（第 238 行），**没有调用 `CastRay`**。
而类头部注释写的是"通过物理射线防止穿越障碍物"——注释与实现不符。
**后果**：无避障代理理论上可能穿过标记为不可通行的窄墙（A* 路径是绕开的，但直线插值可能切角穿墙）。
**改进**：补上和阶段 4 相同的射线检测逻辑。

### 12.2 阶段 4 射线方向滞后一帧

射线用的是 `agent.ValueRO.CurrentVelocity`（上一帧的速度），而实际移动用的是刚算出来的 `newVel3`。
在急转弯时，检测方向可能和实际移动方向不一致。
**改进**：改用 `newVel3` 做射线方向。

### 12.3 射线循环和偏移是"占位代码"

```csharp
for (int i = 0; i < 1; i++)
{
    float3 offset = agentTransform.ValueRW.Right() * (agent.ValueRO.Radius * 0.0f);
```

`i < 1` 且偏移乘 `0.0f` → 只有一条正前方射线，宽度为 0。
**改进**：若需要更可靠的防穿墙，可以发射多条（左中右）射线，偏移用真实半径比例。

### 12.4 阶段 4 最后一个点的阈值与阶段 2 不一致

- 阶段 2：`Radius + StoppingDistance`
- 阶段 4：只有 `Radius`

这会导致避障代理更晚切换到"到达"状态。是否有意为之无从得知，可能是 bug，也可能是为了避免避障代理过早停止造成堵塞。**修改行为前建议先跑 Demo 观察。**

### 12.5 `ScheduleBatch` 的批次大小可能除以零

```csharp
batchQueryJob.ScheduleBatch(avoidanceAgentsPositions.Length, avoidanceAgentsPositions.Length / 32).Complete();
```

如果避障代理少于 32 个，`Length / 32 == 0`，可能导致 Job 调度异常。
**改进**：`math.max(1, length / 32)`。

### 12.6 `allAgents` 只写不读

`NativeList<Entity> allAgents` 在阶段 1 里 `Add`，但全文件没有任何读取它的地方，最后只是 `Dispose()`。
属于残留代码，可以删掉以减少无用的内存分配。

### 12.7 Lookup 直接索引的前提

`AllAgentsNeighbours[e]`、`AllPathFollowers[otherEntity]`、`AllAgents[otherEntity]` 都是直接索引。
如果 Entity 缺少对应组件会抛异常。当前安全是因为查询和组件添加逻辑（`ASAgentAuthoring` Baker）保证了这些组件成对出现。**手动创建代理时要记得补齐所有必需组件。**

### 12.8 `ecb.DestroyEntity` 是延迟的

阶段 1 里 `DestroyEntity` 只是记入命令缓冲，要到帧末 `Playback` 才真正删除。
所以同一帧内其他系统仍能读到这个工单 Entity——这是 ECS 的标准做法，但调试时要注意"Entity 好像还没被删"的现象。

---

## 13. 一帧的完整时序图

```mermaid
sequenceDiagram
    participant Q as PathfindingRequestSystem
    participant P as PathfindingSystem
    participant M as AgentMovementSystem
    participant E as 代理 Entity

    Note over Q: 帧开始
    Q->>Q: 扫描 RequestGiven=false 的代理<br/>加入全局队列
    Q->>Q: 每帧取出 ≤ MaxPathfindingOpsPerFrame 个请求<br/>创建寻路操作 Entity
    P->>P: 并行执行 A*（IJobParallelFor）<br/>写路径点和 FinishedSearch
    M->>E: 阶段1：读 FinishedSearch<br/>复制路径 → 销毁工单
    M->>Q: 目标移动？RequestGiven = false<br/>（下一帧重新寻路）
    M->>E: 阶段2：无避障代理<br/>沿路径点前进 + 转向
    M->>M: 阶段3：KD-Tree 重建 + 批量 KNN<br/>填充邻居缓冲
    M->>E: 阶段4：避障代理<br/>ORCA 算速度 → 射线检测 → 更新位置
    Note over M: 帧末：释放 Native 内存，ECB Playback
```

---

## 14. 常见问题 FAQ

**Q1：为什么我的代理不动？**
按顺序排查：
1. `ASPathfindingRequester.RequestGiven` 是否为 `false`（触发请求）？
2. `PathfindingSystem` 是否在执行（`FinishedSearch` 是否为 `true`）？
3. `ASPathFollower.PathAvailable` 是否为 `true`？
4. `DestinationReached` 是否已经是 `true`？
5. `MaxSpeed` 是否大于 0？

**Q2：代理到达后停不下来/一直抖？**
检查 `StoppingDistance` 是否太小；避障代理还要看 `TimeHorizon`（太小会抖）和邻居的 `IgnoreAvoidanceWhenDestReached` 设置。

**Q3：代理会穿过墙？**
A* 路径本身是绕开障碍的，但直线切角可能穿窄墙。参考 12.1~12.3 节的射线检测问题；无避障代理目前完全没有射线检测。

**Q4：开了避障后性能很差？**
1. 减小 `AvoidanceNeighbours`（4~6 通常够用）；
2. 让到达的代理设置 `IgnoreAvoidanceWhenDestReached = true`；
3. 检查 `MaxPathfindingOpsPerFrame` 是否过大导致寻路抢占主线程。

**Q5：目标一直在移动，代理跟不上？**
`RequestGiven=false` 触发的新请求会排队，受 `MaxPathfindingOpsPerFrame` 限制；重算频率受 `distancesq > 0.01` 阈值控制。可以提高每帧寻路额度，或适当降低目标移动判定阈值。

**Q6：我想给代理换目标，该怎么做？**
设置 `ASPathfindingRequester.Destination` 为新坐标，再把 `RequestGiven` 设为 `false`。下一帧 `PathfindingRequestSystem` 会自动处理。不要手动改 `RequestEntity`。

---

## 附录：关键源码位置索引

| 内容 | 文件 | 行号 |
|---|---|---|
| 系统注释与声明 | `Systems/AgentMovementSystem.cs` | 15–33 |
| OnCreate / OnUpdate 准备 | 同上 | 45–84 |
| 阶段 1：结果同步 + 目标追踪 | 同上 | 89–160 |
| 阶段 2：无避障移动 | 同上 | 165–250 |
| 阶段 3：KD-Tree + KNN | 同上 | 255–313 |
| 阶段 4：避障移动 | 同上 | 318–438 |
| `CalculateFinalVelocity`（ORCA 约束线） | 同上 | 512–611 |
| `FindOptimalPath`（2D LP 子问题） | 同上 | 621–694 |
| `FindSubOptimalPath`（第一阶段 LP） | 同上 | 706–737 |
| `FindSubOptimalPathWithLines`（第二阶段 LP） | 同上 | 749–811 |
| 组件定义 | `ASAgent.cs` | 全文 |
| 工单数据结构 | `ASPathfindingOperation.cs` | 全文 |
| 网格参数 | `ASGrid.cs` | 全文 |
| ASLine | `Utility/ASLine.cs` | 全文 |
| 坐标转换 | `Utility/PathfindingUtility.cs` | 22–25 |
| KNN Job | `Utility/KNN/KnnJobs.cs` | 146–214（批量查询）、403–424（建树） |
| 请求系统 | `Systems/PathfindingRequestSystem.cs` | 全文 |
| A* 系统 | `Systems/PathfindingSystem.cs` | 全文 |
| Demo 配置示例 | `Demos/CircleOfAgents/COASpawnerSystem.cs` | 100–118 |

---

*文档基于当前代码库状态整理。若代码更新，请以源码为准。*
