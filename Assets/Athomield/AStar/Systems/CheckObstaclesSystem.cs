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
    partial struct CheckObstaclesSystem : ISystem
    {
        private bool mHasCheckedForObstacles;
        private bool mHasCheckedForPenalties;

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
                if (grid.ValueRO.RefreshGrid)
                {
                    grid.ValueRW.RefreshGrid = false;
                    mHasCheckedForObstacles = false;
                    mHasCheckedForPenalties = false;
                    gridRefreshed = true;
                }
                
                if (!mHasCheckedForObstacles)
                {
                    DynamicBuffer<ASGridNodesBufferComponent> nodes = SystemAPI.GetBuffer<ASGridNodesBufferComponent>(entity);
                    CheckForObstacles(grid.ValueRO, nodes, transform, ref state);

                    mHasCheckedForObstacles = true;
                    grid.ValueRW.RefreshIslands = true; //refresh islands after
                }

                if (grid.ValueRO.RecalcPathsAfterGridRefresh && gridRefreshed)
                {
                    foreach (var  (requester, follower) in SystemAPI.Query<RefRW<ASPathfindingRequester>, RefRO<ASPathFollower>>())
                    {
                        if (!follower.ValueRO.DestinationReached)
                        {
                            requester.ValueRW.RequestGiven = false;
                        }
                    }
                }
            }
        }
        
        private void CheckForObstacles(ASGrid _grid, DynamicBuffer<ASGridNodesBufferComponent> _nodes, LocalTransform _transform, ref SystemState _state)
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
                    nn.Node.IsAccessible = true;
                    nn.Node.Penalty = 0;
                    _nodes[iindex] = nn;

                    EntityQueryBuilder builder = new EntityQueryBuilder(Allocator.Temp).WithAll<PhysicsWorldSingleton>();
                    EntityQuery singletonQuery = _state.EntityManager.CreateEntityQuery(builder);
                    var physicsWorld = singletonQuery.GetSingleton<PhysicsWorldSingleton>().PhysicsWorld;
                    singletonQuery.Dispose();

                    float3 extents = new float3(1, 1, 1) * (_grid.NodeSize/2);
                    float3 worldCoords = GridUtility.GridCoordsToWorld(x, y, _grid, _transform);

                    NativeList<DistanceHit> results = new NativeList<DistanceHit>(Allocator.Temp);

                    bool isAccessible = !physicsWorld.OverlapBox(worldCoords, quaternion.identity, extents, ref results, new CollisionFilter()
                    {
                        BelongsTo = ~0u,
                        CollidesWith = (uint)_grid.InaccessibleLMIndex | (uint)_grid.PenaltyLMIndex,
                        GroupIndex = 0
                    });

                    for (int i = 0; i < results.Length; i++)
                    {
                        if (mAllObstacles.HasComponent(results[i].Entity))
                        {
                            int index;
                            if (_grid.NodeXCount > _grid.NodeYCount)
                                index = x + y * d;
                            else index = y + x * d;

                            ASObstacle obstacle = mAllObstacles[results[i].Entity];
                            var newNodes = _nodes[index];
                            newNodes.Node.IsAccessible = isAccessible;
                            newNodes.Node.Penalty = obstacle.PenaltyOnObstacleValue;
                            _nodes[index] = newNodes;
                        }

                        if (mAllPenalties.HasComponent(results[i].Entity))
                        {
                            int index;
                            if (_grid.NodeXCount > _grid.NodeYCount)
                                index = x + y * d;
                            else index = y + x * d;

                            ASPenalty penalty = mAllPenalties[results[i].Entity];
                            var newNodes = _nodes[index];
                            newNodes.Node.Penalty = penalty.PenaltyValue + newNodes.Node.Penalty;
                            _nodes[index] = newNodes;
                        }
                    }
            
                    results.Dispose();
                }
            }

            BlurPenalties(3, _grid, _nodes);
        }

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

        void BlurPenalties(int _blurSize, ASGrid _grid, DynamicBuffer<ASGridNodesBufferComponent> _nodes)
        {
            int kernelSize = _blurSize * 2 + 1;
            int d = _grid.NodeXCount > _grid.NodeYCount ? _grid.NodeXCount : _grid.NodeYCount;

            NativeArray<int> horizontalPass = new NativeArray<int>(_grid.NodeXCount * _grid.NodeYCount, Allocator.TempJob);
            NativeArray<int> verticalPass = new NativeArray<int>(_grid.NodeXCount * _grid.NodeYCount, Allocator.TempJob);

            for (int y = 0; y < _grid.NodeYCount; y++)
            {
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

                for (int x = 1; x < _grid.NodeXCount; x++)
                {
                    int removeIndex = math.clamp(x - _blurSize - 1, 0, _grid.NodeXCount);
                    int addIndex = math.clamp(x + _blurSize, 0, _grid.NodeXCount - 1);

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
                    else prevhpIndex = y + (x -1) * d;


                    horizontalPass[hpIndex] = horizontalPass[prevhpIndex] - _nodes[removehpIndex].Node.Penalty + _nodes[addhpIndex].Node.Penalty;
                }
            }

            for (int x = 0; x < _grid.NodeXCount; x++)
            {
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

                    verticalPass[vpIndex] = verticalPass[prevvpIndex] - horizontalPass[removevpIndex] + horizontalPass[addvpIndex];

                    int blurredWeight = (int)math.round((float)verticalPass[vpIndex] / (kernelSize * kernelSize));

                    int index;
                    if (_grid.NodeXCount > _grid.NodeYCount)
                        index = x + y * d;
                    else index = y + x * d;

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