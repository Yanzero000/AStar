using Unity.Burst;
using Unity.Entities;
using System.Collections;
using System.Collections.Generic;
using UnityEngine;
using Unity.Physics;
using Unity.Collections;
using Unity.Mathematics;
using Unity.Transforms;

namespace Athomield.AStar
{
    /// <summary>
    /// 障碍物和地形惩罚检测系统。
    ///
    /// 职责：
    /// 1. 遍历所有网格节点，通过物理 OverlapBox 检测该节点区域内的碰撞体
    /// 2. 根据碰撞体上的 ASObstacle 组件标记节点为不可通行（IsAccessible = false）
    /// 3. 根据 ASObstacle/ASPenalty 组件叠加节点惩罚值
    /// 4. 对惩罚值进行高斯模糊（箱式滤波近似），使惩罚平滑扩散到周边节点
    /// 5. 触发岛屿重新计算（设置 RefreshIslands = true）
    ///
    /// 触发条件：网格 RefreshGrid 标志为 true 时（初始化或障碍物变化后）
    /// </summary>
    partial struct CheckObstaclesSystem : ISystem
    {
        // 是否已完成障碍物扫描（避免每帧重复扫描）
        private bool mHasCheckedForObstacles;
        // 是否已完成惩罚扫描（当前版本 CheckForPenalties 已合并入 CheckForObstacles）
        private bool mHasCheckedForPenalties;

        // 组件查找缓存（减少每帧重复创建的开销）
        ComponentLookup<ASObstacle> mAllObstacles;
        ComponentLookup<ASPenalty> mAllPenalties;

        [BurstCompile]
        public void OnCreate(ref SystemState state)
        {
            mHasCheckedForObstacles = false;
            mHasCheckedForPenalties = false;

            mAllObstacles = state.GetComponentLookup<ASObstacle>();
            mAllPenalties = state.GetComponentLookup<ASPenalty>();
        }

        [BurstCompile]
        public void OnUpdate(ref SystemState state)
        {
            mAllObstacles.Update(ref state);
            mAllPenalties.Update(ref state);

            foreach (var (grid, transform, entity) in SystemAPI.Query<RefRW<ASGrid>, LocalTransform>().WithEntityAccess())
            {
                bool gridRefreshed = false;

                // 检测到 RefreshGrid 请求时，重置扫描状态
                if (grid.ValueRO.RefreshGrid)
                {
                    grid.ValueRW.RefreshGrid = false;
                    mHasCheckedForObstacles = false;
                    mHasCheckedForPenalties = false;
                    gridRefreshed = true;
                }

                // 执行障碍物和惩罚扫描（仅在需要时执行）
                if (!mHasCheckedForObstacles)
                {
                    DynamicBuffer<ASGridNodesBufferComponent> nodes = SystemAPI.GetBuffer<ASGridNodesBufferComponent>(entity);
                    CheckForObstacles(grid.ValueRO, nodes, transform, ref state);

                    mHasCheckedForObstacles = true;
                    grid.ValueRW.RefreshIslands = true; // 扫描完成后触发岛屿重新计算
                }

                // 如果配置了"网格刷新后重新寻路"，通知所有未到达目标的代理重新请求路径
                if (grid.ValueRO.RecalcPathsAfterGridRefresh && gridRefreshed)
                {
                    foreach (var (requester, follower) in SystemAPI.Query<RefRW<ASPathfindingRequester>, RefRO<ASPathFollower>>())
                    {
                        if (!follower.ValueRO.DestinationReached)
                        {
                            requester.ValueRW.RequestGiven = false; // 重置请求标志，触发重新寻路
                        }
                    }
                }
            }
        }

        /// <summary>
        /// 遍历所有网格节点，通过 OverlapBox 物理查询检测障碍物和惩罚区域，
        /// 更新节点的 IsAccessible 和 Penalty 值，最后执行高斯模糊平滑惩罚分布
        /// </summary>
        private void CheckForObstacles(ASGrid _grid, DynamicBuffer<ASGridNodesBufferComponent> _nodes, LocalTransform _transform, ref SystemState _state)
        {
            int d = _grid.NodeXCount > _grid.NodeYCount ? _grid.NodeXCount : _grid.NodeYCount;

            for (int x = 0; x < _grid.NodeXCount; x++)
            {
                for (int y = 0; y < _grid.NodeYCount; y++)
                {
                    // 计算节点的一维索引
                    int iindex;
                    if (_grid.NodeXCount > _grid.NodeYCount)
                        iindex = x + y * d;
                    else iindex = y + x * d;

                    // 重置节点状态（每次刷新时清除旧数据）
                    var nn = _nodes[iindex];
                    nn.Node.IsAccessible = true;
                    nn.Node.Penalty = 0;
                    _nodes[iindex] = nn;

                    // 获取当前帧的 Unity Physics 世界
                    EntityQueryBuilder builder = new EntityQueryBuilder(Allocator.Temp).WithAll<PhysicsWorldSingleton>();
                    EntityQuery singletonQuery = _state.EntityManager.CreateEntityQuery(builder);
                    var physicsWorld = singletonQuery.GetSingleton<PhysicsWorldSingleton>().PhysicsWorld;
                    singletonQuery.Dispose();

                    // 定义与节点同等大小的检测盒（从节点中心向四周扩展 NodeSize/2）
                    float3 extents = new float3(1, 1, 1) * (_grid.NodeSize / 2);
                    float3 worldCoords = GridUtility.GridCoordsToWorld(x, y, _grid, _transform);

                    NativeList<DistanceHit> results = new NativeList<DistanceHit>(Allocator.Temp);

                    // OverlapBox：检测与该节点区域重叠的所有碰撞体
                    // CollidesWith = 不可通行层 | 惩罚层（两者都查）
                    bool isAccessible = !physicsWorld.OverlapBox(worldCoords, quaternion.identity, extents, ref results, new CollisionFilter()
                    {
                        BelongsTo = ~0u,         // 属于任意层
                        CollidesWith = (uint)_grid.InaccessibleLMIndex | (uint)_grid.PenaltyLMIndex,
                        GroupIndex = 0
                    });

                    // 处理查询结果中的每个碰撞体
                    for (int i = 0; i < results.Length; i++)
                    {
                        // 处理障碍物组件：标记节点不可通行并设置边缘惩罚
                        if (mAllObstacles.HasComponent(results[i].Entity))
                        {
                            int index;
                            if (_grid.NodeXCount > _grid.NodeYCount)
                                index = x + y * d;
                            else index = y + x * d;

                            ASObstacle obstacle = mAllObstacles[results[i].Entity];
                            var newNodes = _nodes[index];
                            newNodes.Node.IsAccessible = isAccessible;           // 由 OverlapBox 的 bool 返回值决定
                            newNodes.Node.Penalty = obstacle.PenaltyOnObstacleValue; // 障碍物边缘惩罚
                            _nodes[index] = newNodes;
                        }

                        // 处理惩罚区域组件：叠加地形惩罚值（可与障碍物惩罚叠加）
                        if (mAllPenalties.HasComponent(results[i].Entity))
                        {
                            int index;
                            if (_grid.NodeXCount > _grid.NodeYCount)
                                index = x + y * d;
                            else index = y + x * d;

                            ASPenalty penalty = mAllPenalties[results[i].Entity];
                            var newNodes = _nodes[index];
                            newNodes.Node.Penalty = penalty.PenaltyValue + newNodes.Node.Penalty; // 叠加惩罚
                            _nodes[index] = newNodes;
                        }
                    }

                    results.Dispose();
                }
            }

            // 对所有节点的惩罚值进行高斯模糊（半径 3 = 7x7 核），使边缘惩罚平滑扩散
            BlurPenalties(3, _grid, _nodes);
        }

        /// <summary>
        /// 仅扫描惩罚区域（不检测障碍物），已合并入 CheckForObstacles，保留备用
        /// </summary>
        private void CheckForPenalties(ASGrid _grid, DynamicBuffer<ASGridNodesBufferComponent> _nodes, LocalTransform _transform, ref SystemState _state)
        {
            int d = _grid.NodeXCount > _grid.NodeYCount ? _grid.NodeXCount : _grid.NodeYCount;

            for (int x = 0; x < _grid.NodeXCount; x++)
            {
                for (int y = 0; y < _grid.NodeYCount; y++)
                {
                    int iindex;
                    if (_grid.NodeXCount > _grid.NodeYCount)
                        iindex = x + y * d;
                    else iindex = y + x * d;

                    var nn = _nodes[iindex];
                    nn.Node.Penalty = 0;
                    _nodes[iindex] = nn;

                    EntityQueryBuilder builder = new EntityQueryBuilder(Allocator.Temp).WithAll<PhysicsWorldSingleton>();
                    EntityQuery singletonQuery = _state.EntityManager.CreateEntityQuery(builder);
                    var physicsWorld = singletonQuery.GetSingleton<PhysicsWorldSingleton>().PhysicsWorld;
                    singletonQuery.Dispose();

                    float3 extents = new float3(1, 1, 1) * (_grid.NodeSize / 2);
                    float3 worldCoords = GridUtility.GridCoordsToWorld(x, y, _grid, _transform);

                    NativeList<DistanceHit> results = new NativeList<DistanceHit>(Allocator.Temp);

                    physicsWorld.OverlapBox(worldCoords, quaternion.identity, extents, ref results, new CollisionFilter()
                    {
                        BelongsTo = ~0u,
                        CollidesWith = (uint)_grid.PenaltyLMIndex,
                        GroupIndex = 0
                    });

                    for (int i = 0; i < results.Length; i++)
                    {
                        if (mAllPenalties.HasComponent(results[i].Entity))
                        {
                            int index;
                            if (_grid.NodeXCount > _grid.NodeYCount)
                                index = x + y * d;
                            else index = y + x * d;

                            ASPenalty penalty = mAllPenalties[results[i].Entity];
                            var newNodes = _nodes[index];
                            newNodes.Node.Penalty = penalty.PenaltyValue;
                            _nodes[index] = newNodes;
                        }
                    }

                    results.Dispose();
                }
            }

            BlurPenalties(3, _grid, _nodes);
        }

        /// <summary>
        /// 对所有节点的惩罚值进行高斯模糊（使用可分离的箱式滤波近似高斯模糊）。
        ///
        /// 原理：二维高斯模糊 = 先水平方向 1D 箱式滤波 + 再垂直方向 1D 箱式滤波
        /// 滑动窗口算法保证每次加减各一个元素，时间复杂度 O(N)（而非朴素的 O(N * kernel²)）
        ///
        /// 效果：原本集中在障碍物节点上的高惩罚值会平滑扩散到周边 blurSize 个节点，
        /// 让 A* 自然规划出远离障碍物边缘的路径
        /// </summary>
        /// <param name="_blurSize">模糊半径（推荐值 3，kernel 大小 = 2*3+1 = 7）</param>
        void BlurPenalties(int _blurSize, ASGrid _grid, DynamicBuffer<ASGridNodesBufferComponent> _nodes)
        {
            int kernelSize = _blurSize * 2 + 1; // 核大小（7x7）
            int d = _grid.NodeXCount > _grid.NodeYCount ? _grid.NodeXCount : _grid.NodeYCount;

            // 水平方向和垂直方向的中间结果数组
            NativeArray<int> horizontalPass = new NativeArray<int>(_grid.NodeXCount * _grid.NodeYCount, Allocator.TempJob);
            NativeArray<int> verticalPass = new NativeArray<int>(_grid.NodeXCount * _grid.NodeYCount, Allocator.TempJob);

            // ======== 第一遍：水平方向箱式滤波 ========
            // 对每行，使用滑动窗口累加 [x-blurSize, x+blurSize] 范围内的惩罚值
            for (int y = 0; y < _grid.NodeYCount; y++)
            {
                // 初始化第一列（x=0）的滑动窗口：累加 [-blurSize, blurSize] 范围（左侧 clamp 到 0）
                for (int x = -_blurSize; x <= _blurSize; x++)
                {
                    int clampX = math.clamp(x, 0, _blurSize);
                    int index;
                    if (_grid.NodeXCount > _grid.NodeYCount)
                        index = clampX + y * d;
                    else index = y + clampX * d;

                    int hpIndex;
                    if (_grid.NodeXCount > _grid.NodeYCount)
                        hpIndex = 0 + y * d;
                    else hpIndex = y + 0 * d;

                    horizontalPass[hpIndex] += _nodes[index].Node.Penalty;
                }

                // 滑动窗口：每次向右移动一格，减去最左边的值，加上最右边的新值
                for (int x = 1; x < _grid.NodeXCount; x++)
                {
                    int removeIndex = math.clamp(x - _blurSize - 1, 0, _grid.NodeXCount);
                    int addIndex = math.clamp(x + _blurSize, 0, _grid.NodeXCount - 1);

                    // 计算相关一维索引（省略重复代码说明）
                    int removehpIndex;
                    if (_grid.NodeXCount > _grid.NodeYCount)
                        removehpIndex = removeIndex + y * d;
                    else removehpIndex = y + removeIndex * d;

                    int addhpIndex;
                    if (_grid.NodeXCount > _grid.NodeYCount)
                        addhpIndex = addIndex + y * d;
                    else addhpIndex = y + addIndex * d;

                    int hpIndex;
                    if (_grid.NodeXCount > _grid.NodeYCount)
                        hpIndex = x + y * d;
                    else hpIndex = y + x * d;

                    int prevhpIndex;
                    if (_grid.NodeXCount > _grid.NodeYCount)
                        prevhpIndex = (x - 1) + y * d;
                    else prevhpIndex = y + (x - 1) * d;

                    // 滑动：窗口和 = 前一个窗口和 - 离开窗口的值 + 进入窗口的值
                    horizontalPass[hpIndex] = horizontalPass[prevhpIndex] - _nodes[removehpIndex].Node.Penalty + _nodes[addhpIndex].Node.Penalty;
                }
            }

            // ======== 第二遍：垂直方向箱式滤波 ========
            // 对每列，使用滑动窗口累加 [y-blurSize, y+blurSize] 范围内的水平方向结果
            for (int x = 0; x < _grid.NodeXCount; x++)
            {
                // 初始化第一行（y=0）的滑动窗口
                for (int y = -_blurSize; y <= _blurSize; y++)
                {
                    int clampY = math.clamp(y, 0, _blurSize);
                    int index;
                    if (_grid.NodeXCount > _grid.NodeYCount)
                        index = x + clampY * d;
                    else index = clampY + x * d;

                    int vpIndex;
                    if (_grid.NodeXCount > _grid.NodeYCount)
                        vpIndex = x + 0 * d;
                    else vpIndex = 0 + x * d;

                    verticalPass[vpIndex] += horizontalPass[index];
                }

                // 滑动窗口
                for (int y = 1; y < _grid.NodeYCount; y++)
                {
                    int vpIndex;
                    if (_grid.NodeXCount > _grid.NodeYCount)
                        vpIndex = x + y * d;
                    else vpIndex = y + x * d;

                    int prevvpIndex;
                    if (_grid.NodeXCount > _grid.NodeYCount)
                        prevvpIndex = x + (y - 1) * d;
                    else prevvpIndex = (y - 1) + x * d;

                    int removeIndex = math.clamp(y - _blurSize - 1, 0, _grid.NodeYCount);
                    int addIndex = math.clamp(y + _blurSize, 0, _grid.NodeYCount - 1);

                    int removevpIndex;
                    if (_grid.NodeXCount > _grid.NodeYCount)
                        removevpIndex = x + removeIndex * d;
                    else removevpIndex = removeIndex + x * d;

                    int addvpIndex;
                    if (_grid.NodeXCount > _grid.NodeYCount)
                        addvpIndex = x + addIndex * d;
                    else addvpIndex = addIndex + x * d;

                    // 垂直方向滑动
                    verticalPass[vpIndex] = verticalPass[prevvpIndex] - horizontalPass[removevpIndex] + horizontalPass[addvpIndex];

                    // 最终模糊值 = 两次滑动窗口之和 / 核面积（kernelSize²）
                    int blurredWeight = (int)math.round((float)verticalPass[vpIndex] / (kernelSize * kernelSize));

                    int index;
                    if (_grid.NodeXCount > _grid.NodeYCount)
                        index = x + y * d;
                    else index = y + x * d;

                    // 将模糊后的惩罚值写回节点
                    ASNode newNode = _nodes[index].Node;
                    newNode.Penalty = blurredWeight;
                    _nodes[index] = new ASGridNodesBufferComponent() { Node = newNode };
                }
            }

            horizontalPass.Dispose();
            verticalPass.Dispose();
        }
    }
}
