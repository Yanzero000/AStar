# KNN 模块技术文档

> 原作者：Vili Volčini / viliwonka（2018）
> 修改：Arthur Brussee（2019）、Ahmed Touil / Athomield（2025）
> 许可证：MIT License

---

## 一、模块概述

本模块实现了基于 **KD 树（K-Dimensional Tree）** 的 **K 近邻（K-Nearest Neighbors，KNN）** 空间查询系统，专为 Unity DOTS（ECS + Job System + Burst Compiler）环境设计。

### 核心能力

| 功能 | 说明 |
|------|------|
| **K 近邻查询** | 找出空间中距给定点最近的 K 个点 |
| **范围查询** | 找出空间中所有在给定半径内的点 |
| **批量并行查询** | 对大量查询点并行执行，充分利用多核 CPU |
| **Job System 兼容** | 所有查询均可作为 Unity Job 异步调度 |
| **Burst 编译** | 所有 Job 均标注 `[BurstCompile]`，编译为高性能原生代码 |
| **零 GC** | 全程使用 NativeCollection / unsafe 指针，无托管堆分配 |

### 典型应用场景

- **A\* 寻路**：快速找到网格节点附近的障碍物或代理
- **碰撞检测预处理**：筛选潜在碰撞对象
- **群体行为（Boids/Flocking）**：每帧查询邻居代理
- **动态障碍物感知**：代理感知周围一定范围内的其他实体

---

## 二、文件结构

```
KNN/
├── KDBounds.cs        # 轴对齐包围盒（AABB）
├── KDNode.cs          # KD 树节点数据结构
├── QueryNode.cs       # 查询优先队列中的节点元素
├── MinMaxHeap.cs      # 泛型最小/最大二叉堆
├── KnnContainer.cs    # KD 树核心容器 + KNN 查询逻辑
└── KnnJobs.cs         # Unity Job System 封装
```

---

## 三、核心数据结构

### 3.1 KdNodeBounds（KD 树节点包围盒）

**文件**：`KDBounds.cs`
**命名空间**：`KNN.Internal`

```csharp
public struct KdNodeBounds {
    public float3 Min;   // 包围盒最小角点
    public float3 Max;   // 包围盒最大角点
    public float3 Size;  // 各轴尺寸（Max - Min，只读属性）
    public float3 ClosestPoint(float3 point); // 点到包围盒的最近点
}
```

每个 KD 树节点都关联一个 AABB（轴对齐包围盒），用来描述该节点所覆盖的空间区域。

#### ClosestPoint 的作用

```
情况 A：点在包围盒内部
  → ClosestPoint = 点本身（clamp 不改变值）
  → 距离 = 0，必须访问该节点

情况 B：点在包围盒外部
  → ClosestPoint = 包围盒表面上距点最近的角/边/面上的点
  → 距离 > 0，若距离已超过当前最远近邻，可跳过该节点（剪枝）
```

`ClosestPoint` 是 KNN 剪枝的核心：通过判断"该节点包围盒内最近可能的距离"是否大于"当前已知最远近邻距离"，决定是否跳过整个子树，避免大量无效遍历。

---

### 3.2 KdNode（KD 树节点）

**文件**：`KDNode.cs`
**命名空间**：`KNN.Internal`

```csharp
public struct KdNode {
    public KdNodeBounds Bounds;       // 该节点覆盖的包围盒
    public int Start;                 // 管理的点区间起始（在排列数组中）
    public int End;                   // 管理的点区间结束（不含）
    public int PartitionAxis;         // 分割轴：0=X，1=Y，2=Z，-1=叶节点
    public float PartitionCoordinate; // 分割平面在分割轴上的坐标
    public int NegativeChildIndex;    // 负子节点索引（坐标 < 分割值的点）
    public int PositiveChildIndex;    // 正子节点索引（坐标 >= 分割值的点）
    public int Count;                 // 节点包含的点数（End - Start）
    public bool Leaf;                 // 是否为叶节点（PartitionAxis == -1）
}
```

#### 节点类型

| 节点类型 | PartitionAxis | 子节点 | 作用 |
|---------|--------------|--------|------|
| **内部节点** | 0 / 1 / 2 | 有左右子节点 | 描述分割信息，不直接存储点 |
| **叶节点** | -1 | 无子节点 | 直接包含点数据，数量 ≤ 64 |

#### 空间分割示意

```
父节点包围盒（X 轴分割，splitPivot = 5.0）：
┌─────────────────────────┐
│                         │
│   负子节点（X < 5）     │   正子节点（X >= 5）
│   [Min.x, 5.0]         │   [5.0, Max.x]
│                         │
└─────────────────────────┘
```

---

### 3.3 QueryNode（查询节点）

**文件**：`QueryNode.cs`
**命名空间**：`KNN.Internal`

```csharp
public struct QueryNode {
    public int NodeIndex;           // KD 树节点在 m_nodes 中的索引
    public float3 TempClosestPoint; // 查询点到该节点包围盒的当前最近点估算
    public float Distance;          // 到 TempClosestPoint 的平方距离（优先级键）
}
```

`QueryNode` 是 KNN 搜索的优先队列（最小堆）中的元素，按 `Distance` 从小到大排序，优先访问最可能包含近邻的节点。

#### TempClosestPoint 的增量更新

遍历树时，子节点的最近点不必重新从包围盒计算，只需将父节点的 `TempClosestPoint` 在分割轴上的坐标修改为分割坐标：

```csharp
// 处理"另一侧"子节点时：
tempClosestPoint[partitionAxis] = partitionCoord;
// 这个修改后的点即为另一侧子节点包围盒的最近点估算
```

---

### 3.4 MinMaxHeap（最小/最大二叉堆）

**文件**：`MinMaxHeap.cs`
**命名空间**：`KNN.Internal`

```csharp
public unsafe struct MinMaxHeap<T> : IDisposable where T : unmanaged {
    public int Count;           // 当前元素数量
    public float HeadValue;     // 堆顶的优先级值
    public bool IsFull;         // 是否已满

    // 构造 / 销毁
    public MinMaxHeap(int startCapacity, Allocator allocator);
    public void Dispose();
    public void Resize(int newSize);

    // 最大堆操作（堆顶为最大值）
    public void PushObjMax(T key, float val);
    public T PopObjMax();

    // 最小堆操作（堆顶为最小值）
    public void PushObjMin(T key, float val);
    public T PopObjMin();
}
```

#### 堆的数组表示

使用数组存储二叉堆，**索引从 1 开始**（0 不使用），父子关系用整数运算表达：

```
索引:   1
       / \
      2   3
     / \ / \
    4  5 6  7

父节点 i 的：
  左子节点 = i * 2
  右子节点 = i * 2 + 1
  父节点   = i / 2
```

#### 在 KNN 中的两种用法

**最大堆（MaxHeap）：维护 K 个最近邻候选**

```
目标：始终保留距离最小的 K 个点
堆顶 = 当前 K 个候选中距离最大的点

当新点距离 < 堆顶距离：
  → 替换堆顶（淘汰最远的候选），堆顶下沉
  → 更新剪枝半径 bssr = 新堆顶距离

当 K 个候选已满时，bssr 动态收紧，越来越多节点被剪枝 → 查询加速
```

**最小堆（MinHeap）：KD 树节点的访问优先队列**

```
目标：优先访问最可能包含近邻的节点
堆顶 = 到查询点距离最小的节点

每次弹出堆顶节点进行处理：
  若距离已 > bssr → 跳过（此后所有节点距离更大，也可跳过）
  若为叶节点 → 遍历其中的点
  若为内部节点 → 将两个子节点推入堆
```

#### 时间复杂度

| 操作 | 复杂度 |
|------|--------|
| Push（插入） | O(log n) |
| Pop（弹出堆顶） | O(log n) |
| 查看堆顶 | O(1) |

---

## 四、核心容器：KnnContainer

**文件**：`KnnContainer.cs`
**命名空间**：`KNN`

### 4.1 内部数据布局

```csharp
public struct KnnContainer : IDisposable {
    public NativeArray<float3> Points;   // 原始点集（不复制，持有引用）
    NativeArray<int> m_permutation;      // 排列数组（间接索引，避免移动 Points）
    NativeList<KdNode> m_nodes;          // KD 树节点列表
    NativeArray<int> m_rootNodeIndex;    // 根节点索引（单元素数组）
    NativeQueue<int> m_buildQueue;       // 广度优先构建队列
}
```

**排列数组（m_permutation）的作用：**

Points 数组中点的顺序永远不变，KD 树通过重排 `m_permutation` 来组织点的逻辑顺序：

```
Points:       [P0, P1, P2, P3, P4, P5]   ← 不移动
m_permutation:[3,  1,  4,  0,  5,  2]    ← 只重排这个

节点 A 管理 [0, 3)：实际包含 P3, P1, P4
节点 B 管理 [3, 6)：实际包含 P0, P5, P2
```

---

### 4.2 KD 树构建流程

#### 构造函数

```csharp
var container = new KnnContainer(points, buildNow: true, Allocator.Persistent);
```

- `buildNow = true`：立即同步构建（主线程阻塞）
- `buildNow = false`：延迟构建，手动调度 `KnnRebuildJob`

#### Rebuild() 构建步骤

```
1. 清空节点列表
2. 初始化排列数组：[0, 1, 2, ..., n-1]
3. 计算所有点的整体包围盒（MakeBounds）→ 创建根节点
4. 将根节点加入广度优先队列
5. 循环直到队列为空：
   a. 取出节点，执行 SplitNode 分割为正负两个子节点
   b. 若子节点点数 > 64 → 加入队列继续分割
   c. 若子节点点数 ≤ 64 → 成为叶节点，停止
```

#### MakeBounds（包围盒计算优化）

使用**成对比较**将比较次数从 2n 降到 3n/2（节省 25%）：

```
普通方法（2n次比较）：
  对每个点，各与 min 比较一次，与 max 比较一次 → 2次

成对方法（3n/2次比较）：
  取 i0, i1 两个点，先互相比较（1次）：
    i0.x > i1.x → i0 可能是 max候选，i1 可能是 min候选（各1次比较）
  每2个点共3次比较，总计 3n/2 次
```

#### 滑动中点分割（CalculatePivot）

普通中点分割在点集极度偏斜时会产生大量空节点，滑动中点算法解决此问题：

```
Step 1：计算边界中点 midPoint = (boundsStart + boundsEnd) / 2

Step 2：遍历区间内所有点：
  - 若两侧都有点 → 直接返回 midPoint（最理想，树最平衡）

Step 3：若所有点都在左侧（negative）：
  → 返回左侧点中的最大值（分割线紧贴右边，右侧变空节点）

Step 4：若所有点都在右侧（positive）：
  → 返回右侧点中的最小值（分割线紧贴左边，左侧变空节点）
```

```
案例：所有点集中在 [3, 4]，bounds = [0, 10]
  midPoint = 5  → 所有点在左侧
  → 返回 negMax ≈ 4.0（分割线移动到数据实际位置）

优势：避免产生 bounds=[0,5] 且点数=0 的空节点
```

#### Hoare 划分（Partition）

将排列数组重排，使得分割轴坐标 < pivot 的点在左侧，≥ pivot 的在右侧：

```
初始：lp = start-1，rp = end

循环：
  lp → 右移，跳过 < pivot 的元素（它们已在正确位置）
  rp → 左移，跳过 ≥ pivot 的元素（它们已在正确位置）

  若 lp < rp：交换 m_permutation[lp] 和 m_permutation[rp]
  若 lp >= rp：返回 lp 作为分割索引

时间复杂度：O(n)，原地操作
```

---

### 4.3 KNN 查询算法（QueryKNearest）

```csharp
public void QueryKNearest(float3 queryPosition, NativeSlice<int> result)
// result.Length = K，函数返回后 result[i] 为第 i 个近邻的原始索引
```

#### 算法流程（最优先搜索，Best-First Search）

```
初始化：
  MaxHeap（容量 K）：存储当前已知的 K 个最近邻候选
  MinHeap（容量 64）：存储待访问的节点，按距离排序
  bssr = +∞（初始不做距离剪枝）

  将根节点推入 MinHeap

主循环（直到 MinHeap 为空）：
  1. 弹出 MinHeap 堆顶节点（距离最小的待访问节点）
  2. 若节点距离 > bssr → 跳过（后续节点距离更大，同样跳过）
  3. 若为内部节点：
     - 判断查询点在分割平面的哪一侧
     - 先侧子节点直接推入 MinHeap（最近点不变）
     - 远侧子节点将最近点投影到分割平面后推入 MinHeap
  4. 若为叶节点：
     - 遍历其中所有点，计算平方距离
     - 若距离 ≤ bssr → 推入 MaxHeap
     - 当 MaxHeap 已满（Count == K）→ 更新 bssr = MaxHeap.HeadValue（当前最远近邻距离）

收集结果：
  依次从 MaxHeap 弹出 K 个元素写入 result
```

#### 关键剪枝策略

```
bssr（Biggest Smallest Squared Radius）= 当前已知 K 个近邻中最大的平方距离

只要某节点包围盒到查询点的最短距离 > bssr：
  → 该节点内所有点距离都 > bssr
  → 整个子树可安全跳过（不可能改善当前结果）

随着找到更多候选点，bssr 动态减小，剪枝效果越来越强
```

#### 查询复杂度

| 情况 | 复杂度 |
|------|--------|
| 平均 | O(log n) |
| 最坏（点均匀分布破坏树平衡） | O(n) |
| 实际游戏场景 | 接近 O(log n)，极快 |

---

### 4.4 范围查询算法（QueryRange）

```csharp
public void QueryRange(float3 queryPosition, float radius, NativeList<int> result)
// 返回所有在 radius 半径内的点的原始索引
```

与 `QueryKNearest` 算法结构相同，主要区别：

| 对比项 | QueryKNearest | QueryRange |
|--------|--------------|------------|
| **结果数量** | 固定 K 个 | 不固定（范围内所有点） |
| **MaxHeap 容量** | 固定 = K | 动态扩容（初始 32，满后翻倍） |
| **bssr** | 动态更新（随找到近邻而收紧） | 固定 = radius² |
| **结果收集** | 从 MaxHeap 弹出 K 次 | 从 MaxHeap 弹出所有元素 |

---

### 4.5 查询临时内存（KnnQueryTemp）

每次查询创建，查询结束后立即释放（Allocator.Temp，帧内有效）：

```csharp
public struct KnnQueryTemp : IDisposable {
    public MinMaxHeap<int> MaxHeap;         // K 近邻候选堆
    public MinMaxHeap<QueryNode> MinHeap;   // 节点访问优先队列

    public static KnnQueryTemp Create(int kCapacity);
    public void PushQueryNode(int nodeIndex, float3 closestPoint, float3 queryPos);
    public void Dispose();
}
```

---

## 五、Unity Job System 集成

**文件**：`KnnJobs.cs`
**命名空间**：`KNN.Jobs`

### 5.1 可用 Job 类型

| Job | 类型 | 功能 | 适用场景 |
|-----|------|------|---------|
| `QueryKNearestJob` | `IJob` | 单点 K 近邻查询 | 单帧单个查询 |
| `QueryRangeJob` | `IJob` | 单点范围查询 | 单帧单个范围查询 |
| `QueryKNearestBatchJob` | `IJobParallelForBatch` | 批量 K 近邻（并行） | 大量代理同时查询近邻 |
| `QueryRangeBatchJob` | `IJobParallelForBatch` | 批量范围查询（并行） | 大量代理同时查询范围 |
| `KnnRebuildJob` | `IJob` | KD 树重建 | 点集更新后异步重建索引 |

---

### 5.2 单点查询示例

#### K 近邻查询

```csharp
// 准备点集
var points = new NativeArray<float3>(pointCount, Allocator.Persistent);
// ... 填充 points ...

// 构建 KNN 容器（同步构建）
var container = new KnnContainer(points, buildNow: true, Allocator.Persistent);

// 单次 K 近邻查询（k=5）
int k = 5;
var result = new NativeArray<int>(k, Allocator.TempJob);

var job = new QueryKNearestJob(container, queryPosition, result);
job.Schedule().Complete();

// 读取结果：result[i] 是第 i 个近邻在 points 中的索引
for (int i = 0; i < k; i++) {
    float3 nearPoint = points[result[i]];
}

result.Dispose();
container.Dispose();
points.Dispose();
```

#### 范围查询

```csharp
var result = new NativeList<int>(Allocator.TempJob);

var job = new QueryRangeJob(container, queryPosition, radius: 5.0f, result);
job.Schedule().Complete();

// result.Length 为范围内点的数量
for (int i = 0; i < result.Length; i++) {
    float3 nearPoint = points[result[i]];
}

result.Dispose();
```

---

### 5.3 批量并行查询示例

#### 批量 K 近邻查询

```csharp
int queryCount = 1000;  // 查询点数量
int k = 5;              // 每个查询点找 5 个近邻

var queryPositions = new NativeArray<float3>(queryCount, Allocator.TempJob);
// ... 填充 queryPositions（例如所有 Agent 的位置）...

// results 是扁平数组：results[i*k + j] = 第 i 个查询点的第 j 个近邻索引
var results = new NativeArray<int>(queryCount * k, Allocator.TempJob);

var job = new QueryKNearestBatchJob(container, queryPositions, results);
// batchSize 建议 32~128，根据实际性能调整
JobHandle handle = job.ScheduleBatch(queryCount, batchSize: 64);
handle.Complete();

// 读取：第 i 个查询点的近邻
for (int i = 0; i < queryCount; i++) {
    for (int j = 0; j < k; j++) {
        int pointIndex = results[i * k + j];
        float3 nearPoint = points[pointIndex];
    }
}

results.Dispose();
queryPositions.Dispose();
```

#### 批量范围查询

```csharp
int queryCount = 500;
float range = 3.0f;
int maxResultPerQuery = 32; // 每个查询点最多保存多少个结果

var queryPositions = new NativeArray<float3>(queryCount, Allocator.TempJob);
var results = new NativeArray<RangeQueryResult>(queryCount, Allocator.TempJob);

// 预分配每个查询点的结果容器
for (int i = 0; i < queryCount; i++) {
    results[i] = new RangeQueryResult(maxResultPerQuery, Allocator.TempJob);
}

var job = new QueryRangeBatchJob(container, queryPositions, range, results);
job.ScheduleBatch(queryCount, batchSize: 64).Complete();

// 读取结果
for (int i = 0; i < queryCount; i++) {
    var r = results[i];
    for (int j = 0; j < r.Length; j++) {
        int pointIndex = r[j];
        float3 nearPoint = points[pointIndex];
    }
    r.Dispose(); // 必须手动释放
}

results.Dispose();
queryPositions.Dispose();
```

---

### 5.4 异步重建 KD 树

```csharp
// 点集变化后，异步重建 KD 树
var rebuildJob = new KnnRebuildJob(container);
JobHandle rebuildHandle = rebuildJob.Schedule();

// 可以在重建完成之前调度其他不依赖 container 的 Job
// ...

// 依赖重建完成的 Job（如查询 Job）需传入 rebuildHandle
var queryJob = new QueryKNearestBatchJob(container, queryPositions, results);
JobHandle queryHandle = queryJob.ScheduleBatch(queryCount, 64, rebuildHandle);
queryHandle.Complete();
```

---

### 5.5 RangeQueryResult 详解

`RangeQueryResult` 是批量范围查询中每个查询点的结果容器，内部使用 unsafe 指针，零 GC：

```csharp
public unsafe struct RangeQueryResult {
    public int Length;                        // 实际找到的点数量
    public int this[int index] { get; }       // 按索引访问点的原始索引

    public RangeQueryResult(int maxCount, Allocator allocator);
    public void SetResults(NativeList<int> result);  // Job 内部调用
    public void Dispose();                           // 必须手动释放
}
```

> **注意**：若实际结果数量超过 `maxCount`，超出部分会被截断。`maxCount` 建议设置为场景中单点范围内预期最大密度的 1.5～2 倍。

---

## 六、KD 树原理详解

### 6.1 什么是 KD 树

KD 树是一种**二叉空间分割树**，将 K 维空间递归地用轴对齐超平面分割成更小的区域。在 3D 场景中，每次选择 X、Y 或 Z 轴之一作为分割轴，用一个平面将当前区域一分为二。

```
3D 空间的 KD 树分割过程（俯视图，按 X→Y→X→... 循环）：

第一次分割（X 轴）：
┌──────────┬──────────┐
│          │          │
│  左半部  │  右半部  │
│          │          │
└──────────┴──────────┘

第二次分割（Y 轴，对左右各自分割）：
┌──────────┬──────────┐
│  左上    │  右上    │
├──────────┼──────────┤
│  左下    │  右下    │
└──────────┴──────────┘

... 持续分割直到每个区域的点数 ≤ c_maxPointsPerLeafNode（64）
```

### 6.2 为什么选最长轴分割

```
包围盒尺寸：X=10，Y=3，Z=2
→ 选 X 轴分割（最长）

若选短轴分割（Y=3）：
  - 分割效果差，两侧点数量可能严重不均
  - 树深度增加，查询变慢

选最长轴分割：
  - 尽量使两侧点数量均等
  - 子节点包围盒更接近正方体（对查询更友好）
  - 树深度 ≈ log₂(n/64)，最浅
```

### 6.3 查询效率对比

| 数据量 | 暴力遍历 | KD 树查询 |
|--------|---------|-----------|
| 1,000 点 | 1,000 次比较 | ~10 次比较 |
| 10,000 点 | 10,000 次比较 | ~14 次比较 |
| 100,000 点 | 100,000 次比较 | ~17 次比较 |
| 1,000,000 点 | 1,000,000 次比较 | ~20 次比较 |

> 实际性能还受益于 Burst 编译带来的 SIMD 向量化，比理论值更快。

---

## 七、注意事项与限制

### 7.1 已知限制

| 问题 | 描述 | 影响 |
|------|------|------|
| **重叠点** | 当多个点坐标完全相同时，`SplitNode` 可能进入死循环 | 代码中有 TODO 标注，使用时需避免完全重叠的点 |
| **静态点集** | KD 树构建后，若点的位置改变，必须调用 `Rebuild()` 更新索引 | 每帧动态移动的大量点会有较高的重建开销 |
| **Resize 精度问题** | `MinMaxHeap.Resize` 中使用 `sizeof(int)` 复制，对非 int 类型 T 可能不准确 | 当前仅用于 `int` 和 `QueryNode`，暂不影响正确性 |

### 7.2 内存管理

```csharp
// ✅ 正确：使用完毕后释放所有资源
container.Dispose();
points.Dispose();
result.Dispose();

// ❌ 错误：忘记释放 → Unity Editor 会报内存泄漏警告
```

### 7.3 线程安全

- `QueryKNearest` 和 `QueryRange` 是**只读操作**，可以并发调用（多个 Job 同时查询同一个 container）
- `Rebuild()` 是**写操作**，不能与查询操作并发，需等待查询完成后再重建

### 7.4 分配器选择建议

| 分配器 | 生命周期 | 适用场景 |
|--------|---------|---------|
| `Allocator.Temp` | 同帧内（≤4帧） | 查询临时数据（KnnQueryTemp 内部使用） |
| `Allocator.TempJob` | Job 调度到完成 | Job 的输入/输出 NativeArray |
| `Allocator.Persistent` | 手动 Dispose | KnnContainer 本身（跨帧复用） |

---

## 八、性能优化建议

### 8.1 容器复用

```csharp
// ✅ 推荐：容器跨帧复用，只在点集变化时重建
private KnnContainer m_container;

void OnEnable() {
    m_container = new KnnContainer(points, buildNow: true, Allocator.Persistent);
}

void OnDisable() {
    m_container.Dispose();
}

// 点集变化时重建（例如障碍物移动后）
void RebuildIfDirty() {
    if (m_isDirty) {
        new KnnRebuildJob(m_container).Schedule().Complete();
        m_isDirty = false;
    }
}
```

### 8.2 批量查询优先

```csharp
// ❌ 低效：逐个查询（无法并行）
foreach (var agent in agents) {
    var job = new QueryKNearestJob(...);
    job.Schedule().Complete();  // 每次都等待 Job 完成
}

// ✅ 高效：一次批量查询（Job 间并行）
var batchJob = new QueryKNearestBatchJob(container, allAgentPositions, allResults);
batchJob.ScheduleBatch(agentCount, batchSize: 64).Complete();
```

### 8.3 batchSize 调优

`batchSize` 决定每个 Job 线程处理多少个查询：
- **太小**（<16）：线程调度开销过大
- **太大**（>256）：负载不均衡，部分线程空闲
- **推荐**：64～128，根据实际场景的点集密度和查询复杂度测试调整

---

## 九、模块依赖

```
KNN 模块依赖：
├── Unity.Mathematics      → float3、math.clamp、math.lengthsq
├── Unity.Collections      → NativeArray、NativeList、NativeQueue
├── Unity.Collections.LowLevel.Unsafe → UnsafeUtility、AtomicSafetyHandle
├── Unity.Jobs             → IJob、IJobParallelForBatch、JobHandle
└── Unity.Burst            → [BurstCompile]
```

无其他外部依赖，可独立集成到任何 Unity DOTS 项目中。
