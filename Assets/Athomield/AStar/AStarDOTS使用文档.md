# AStarDOTS 使用文档

> AStarDOTS 是一个 Unity Package，为 Unity ECS（Entity Component System）实现了 A* 寻路算法，支持多线程并行寻路与高效的 RVO 代理避障。
>
> Bug 反馈与功能建议请发送邮件至：contactathomield@gmail.com

---

## 一、安装

AStarDOTS 是标准 Unity Package，直接通过以下菜单导入：

```
Assets → Import Package → Custom Package
```

选择对应的 `.unitypackage` 文件导入即可。

---

## 二、概览

### 2.1 Physics Step

场景中必须存在**唯一一个** `Physics Step` Entity，网格才能正确检测障碍物与惩罚区域。

> **注意：** 如果将 `Grid` 预制体拖入 ECS SubScene，则无需手动添加 Physics Step，因为 Grid 预制体已内置 Physics Step。

**重要提醒：** 务必在 Grid 的 Inspector 中设置 `Inaccessible` 和 `Penalties` 两个 LayerMask，并将障碍物 GameObject 放入 Inaccessible 层，惩罚区域放入 Penalty 层。

---

### 2.2 代理（Agent）

**普通代理**所需组件：

| 组件 | 说明 |
| --- | --- |
| `ASAgent` | 代理的基础信息（速度、半径、高度等） |
| `ASPathFollower` | 代理的路径跟随数据 |
| `ASPathfindingRequester` | 向寻路系统请求路径（间接请求，由独立 System 处理） |
| `ASPathBufferComponent` | 存储代理需要跟随的路径点列表 |
| `ASPathfindingResult` | 记录寻路请求是否完成及是否成功 |

**避障代理**：在普通代理组件基础上额外添加：

| 组件 | 说明 |
| --- | --- |
| `ASAvoidanceAgent` | 将代理标记为避障代理 |
| `ASAgentNeighboursBufferComponent` | 存储距离最近的邻居代理列表，用于计算避障 |

**持续追随目标**：若需要代理持续跟随某个 Entity，额外添加：

| 组件 | 说明 |
| --- | --- |
| `ASConstantTargetFollower` | 自动更新 `ASPathfindingRequester` 的目标信息，可设置为仅在目标移动时更新（目标静止时跳过计算） |

---

### 2.3 网格（Grid）

> **重要：场景中同时只允许存在一个 Grid！**

Grid 包含 A* 网格的基础配置信息。如果移动了场景中的障碍物或惩罚区域，**必须手动触发网格更新**：

```csharp
Grid.RefreshGrid = true;
```

---

### 2.4 障碍物与惩罚区域（Obstacles & Penalties）

障碍物和惩罚区域通过**碰撞体检测**识别：

1. 将 GameObject 放入正确的 LayerMask
2. 在该 GameObject 上添加 `ASObstacle` 或 `ASPenalty` 组件

**注意：** 一个 GameObject 不能同时是障碍物和惩罚区域。但障碍物自身可以配置 `PenaltyOnObstacleValue`，使代理不会贴着障碍物边缘行走。

---

### 2.5 系统（Systems）

| System | 职责 |
| --- | --- |
| `PathfindingSystem` | 处理寻路操作队列，将结果写入 `ASPathfindingResult` |
| `CheckObstaclesSystem` | 检测哪些网格节点与障碍物/惩罚区域重叠 |
| `PathfindingRequestSystem` | 为 `PathfindingSystem` 创建寻路操作 Entity |
| `AgentMovementSystem` | 根据寻路结果移动代理，同时负责代理间的 RVO 避障计算 |
| `CheckNodeIslandSystem` | 检测被墙壁隔断的孤立网格区域（岛屿），防止无解寻路 |

---

## 三、场景搭建步骤

### 3.1 必要设置

**Step 1：保存场景并命名**

ECS SubScene 必须在已命名的场景中创建，从空场景开始时先保存场景（`Ctrl+S`）。

**Step 2：创建 ECS SubScene**

在 Hierarchy 中右键点击场景名称，选择 `New Empty SubScene`，为 SubScene 命名并保存（不要修改保存路径）。

> **注意：** 所有需要被 Bake 为 ECS 对象的 GameObject 都必须放在 SubScene 内。

**Step 3：放置 Grid 预制体**

在 Package 的 `Prefabs` 文件夹中找到 `Grid` 预制体，将其拖入 SubScene 作为子对象。

**Step 4：放置 GridDebug 预制体**

将 `GridDebug` 预制体放置在 SubScene **外部**（普通 GameObject）。放置后编辑器视图中应出现网格可视化。

**Step 5：创建 LayerMask**

在 `Tags & Layers` 中新建两个 Layer：

- `Inaccessible`：障碍物层
- `Penalty`：惩罚区域层

**Step 6：配置 Grid LayerMask**

在 SubScene 中选中 Grid，在 `GridAuthoring` 组件的 Inspector 中：

- `Inaccessible Nodes` → 设置为 `Inaccessible` Layer
- `Penalty Nodes` → 设置为 `Penalty` Layer

---

### 3.2 放置障碍物

1. 在 SubScene 内创建一个 Cube
2. 调整 Cube 的大小和位置，使其覆盖网格的某个区域
3. 将 Cube 的 Layer 设置为 `Inaccessible`
4. 在 Cube 上添加 `ASObstacleAuthoring` 组件

> **提示：** 确保障碍物与网格有重叠，否则检测效果不佳。

复制多个障碍物 Cube 分散到网格各处即可构建障碍物场景。

---

### 3.3 添加第一个代理

1. 在场景中创建一个 Plane（可放在 SubScene 内或外，作为地面视觉），位置设为 `(0,0,0)`，Scale 设为 `(3,3,3)`

2. 从 `Prefabs` 文件夹找到 `Agent` 预制体，拖入 SubScene。确认 SubScene 内时，编辑器会显示黄色的代理胶囊体轮廓。

3. 在 `ASAgentAuthoring` 组件中：
   - 勾选 `Ignore Avoidance When Dest Reached`
   - 勾选 `Has Initial Destination`
   - `Initial Destination` 保持默认 `(0,0,0)`

4. 按下 Play，代理会自动向网格中心 `(0,0,0)` 移动。

5. 复制多个 Agent 并分散放置在网格上，即可看到多代理并行寻路与避障效果。

---

## 四、组件 API 参考

### ASAgent

```csharp
public struct ASAgent : IComponentData
{
    public float MaxSpeed;                    // 代理移动速度
    public float Radius;                      // 代理半径
    public float Height;                      // 代理高度
    public float TurnSpeed;                   // 转向速度
    public float NextTargetTouchDistance;     // 判定到达路径点的最小距离
                                              // 建议设为 Grid.NodeSize，设为负值时自动使用 Grid.NodeSize
    public bool IgnoreAvoidanceWhenDestReached; // 到达目标后停止参与避障计算
    public float StoppingDistance;            // 距目标点多远时视为到达
    public float3 CurrentVelocity;            // 当前速度（只读）
}
```

---

### ASPathFollower

```csharp
public struct ASPathFollower : IComponentData
{
    public bool PathAvailable;      // 是否有可用路径
    public int TargetIndex;         // 当前追踪的路径点索引（在 ASPathBufferComponent 中）
    public bool DestinationReached; // 是否已到达目标
}
```

---

### ASPathfindingRequester

```csharp
public struct ASPathfindingRequester : IComponentData
{
    public float3 Destination;   // 目标点世界坐标
    public bool RequestGiven;    // 是否已提交请求；设为 false 可触发重新寻路
    public Entity RequestEntity; // 由系统自动管理，勿手动设置
}
```

> **触发重新寻路：** `requester.RequestGiven = false;`

---

### ASConstantTargetFollower

```csharp
public struct ASConstantTargetFollower : IComponentData
{
    public Entity Target;                  // 追踪目标 Entity（必须有 LocalTransform 组件）
    public bool RecalculateOnStationary;   // 目标静止时是否仍重新计算路径（不推荐设为 true）
    public float3 TargetLastPosition;      // 系统内部使用，记录目标上一帧位置
}
```

---

### ASAvoidanceAgent

```csharp
public struct ASAvoidanceAgent : IComponentData
{
    public float TimeHorizon; // 预测碰撞的时间窗口（推荐值：2）
}
```

---

### ASAgentNeighboursBufferComponent

```csharp
[InternalBufferCapacity(0)]
public struct ASAgentNeighboursBufferComponent : IBufferElementData
{
    public Entity Agent; // 邻居代理 Entity（由系统自动填充，勿手动设置）
}
```

---

### ASPathBufferComponent

```csharp
[InternalBufferCapacity(0)]
public struct ASPathBufferComponent : IBufferElementData
{
    public float3 Point; // 路径点世界坐标
}
```

---

### ASPathfindingResult

```csharp
public struct ASPathfindingResult : IComponentData
{
    public bool PathFound;       // 是否找到路径
    public bool FinishedSearch;  // 寻路操作是否完成
}
```

---

### ASPathfindingOperation

```csharp
public struct ASPathfindingOperation : IComponentData
{
    public float3 StartPoint;  // 起点
    public float3 TargetPoint; // 终点
}
```

---

### ASGrid

```csharp
public struct ASGrid : IComponentData
{
    public float Width, Height;           // 网格总宽高
    public int NodeXCount, NodeYCount;    // X/Y 方向节点数量
    public int InaccessibleLMIndex;       // 不可通行层的 LayerMask 值
    public int PenaltyLMIndex;            // 惩罚层的 LayerMask 值
    public float NodeSize;                // 单个节点大小

    public DifferentIslandsPolicy DifferentIslandsPolicy;
    // 跨岛屿寻路策略：
    //   DontPath          → 不计算路径（推荐）
    //   FindNearestAccessible → 寻找本岛最近可达节点（代理数量多、网格密集时不推荐）

    public int TargetInaccessibleSearchTolerance;
    // 目标不可通行时，向四周搜索可达节点的范围（推荐 10~20，网格越密可适当增大）

    public int AvoidanceNeighbours;       // 每个代理最多考虑的邻居数量（推荐 4~10）
    public bool RecalcPathsAfterGridRefresh; // 网格刷新后是否自动重新计算所有代理路径
    public bool RefreshGrid;              // 设为 true 以触发网格重新扫描（移动障碍物后使用）
    public bool RefreshIslands;           // 网格刷新后自动设为 true，触发岛屿重计算
}
```

---

### ASPathfindingParameters

```csharp
public struct ASPathfindingParameters : IComponentData
{
    public int MaxPathfindingOpsPerFrame; // 每帧最多并行处理的寻路请求数量
}
```

---

### ASNode

```csharp
public struct ASNode : IEquatable<ASNode>, IHeapItem<ASNode>
{
    public bool IsAccessible;       // 该节点是否可通行
    public int X, Y;                // 节点网格坐标
    public int GCost;               // A* 实际代价 G
    public int HCost;               // A* 启发代价 H
    public int Penalty;             // 惩罚值（值越大代理越不愿经过）
    public int HeapIndex;           // 最小堆索引（内部使用）
    public int PreviousNodeIndex;   // 路径回溯用的父节点索引
}
```

---

### ASObstacle

```csharp
public struct ASObstacle : IComponentData
{
    public int PenaltyOnObstacleValue;
    // 障碍物附带的惩罚值，使代理不会紧贴障碍物边缘行走
}
```

---

### ASPenalty

```csharp
public struct ASPenalty : IComponentData
{
    public int PenaltyValue;
    // 惩罚区域的惩罚值，使代理倾向于绕开该区域（可用于引导代理走特定路线）
}
```

---

## 五、常见问题

**Q：移动了障碍物但代理路径没变？**
A：需要手动设置 `Grid.RefreshGrid = true` 触发网格重新扫描。

**Q：代理完全不移动？**
A：检查 `ASPathfindingRequester.RequestGiven` 是否为 `false`（设为 false 才会触发寻路请求）。

**Q：代理目标在障碍物上怎么办？**
A：系统会自动在目标周围按 `TargetInaccessibleSearchTolerance` 范围搜索最近可达节点。

**Q：代理 A 在孤立区域，目标在另一个区域？**
A：取决于 `DifferentIslandsPolicy` 配置。推荐使用 `DontPath`，避免无效的全图搜索。

**Q：多代理性能下降？**
A：调小 `MaxPathfindingOpsPerFrame` 将寻路请求分摊到多帧；调小 `AvoidanceNeighbours` 减少每帧避障计算量。

---

*© 2025 Athomield. 基于 AStarDOTS 官方文档整理。*
