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
    partial struct CheckNodeIslandSystem : ISystem
    {
        private bool mHasCheckedForIslands;

        [BurstCompile]
        public void OnCreate(ref SystemState state)
        {
            mHasCheckedForIslands = true;
        }

        [BurstCompile]
        public void OnUpdate(ref SystemState state)
        {
            int currentIslandID = 0;

            foreach (var (grid, entity) in SystemAPI.Query<RefRW<ASGrid>>().WithEntityAccess())
            {
                if (grid.ValueRO.RefreshIslands)
                {
                    grid.ValueRW.RefreshIslands = false;
                    mHasCheckedForIslands = false;
                }

                if (!mHasCheckedForIslands)
                {
                    DynamicBuffer<ASGridNodesBufferComponent> nodes = SystemAPI.GetBuffer<ASGridNodesBufferComponent>(entity);
                    DynamicBuffer<ASNodeIslandIDBufferComponent> nodesIDs = SystemAPI.GetBuffer<ASNodeIslandIDBufferComponent>(entity);
                    int nodeXCount = grid.ValueRO.NodeXCount;
                    int nodeYCount = grid.ValueRO.NodeYCount;

                    nodesIDs.Length = nodeXCount * nodeYCount;
                    
                    int d = nodeXCount > nodeYCount ? nodeXCount : nodeYCount;
                    NativeArray<bool> visited = new NativeArray<bool>(nodeXCount * nodeYCount, Allocator.Temp);

                    for (int x = 0; x < nodeXCount; x++)
                    {
                        for (int y = 0; y < nodeYCount; y++)
                        {
                            int index;
                            if (nodeXCount > nodeYCount)
                                index = x + y * d;
                            else index = y + x * d;

                            if (!visited[index] && nodes[index].Node.IsAccessible)
                            {
                                CheckIslandDFS(x, y, nodeXCount, nodeYCount, d, nodes, nodesIDs, visited, currentIslandID);

                                currentIslandID++;
                            }
                        }
                    }

                    mHasCheckedForIslands = true;
                }
            }
        }

        private void CheckIslandDFS(int _x, int _y, int _nodeXCount, int _nodeYCount, int _d, DynamicBuffer<ASGridNodesBufferComponent> _nodes, DynamicBuffer<ASNodeIslandIDBufferComponent> _nodesIDs, NativeArray<bool> _visited, int _currentIslandID)
        {
            NativeQueue<(int,int)> nodeQueue = new NativeQueue<(int,int)>(Allocator.Temp);
            nodeQueue.Enqueue((_x,_y));

            while (nodeQueue.Count > 0)
            {
                (int, int) currCorrds = nodeQueue.Dequeue();
                
                if (currCorrds.Item1 < 0 || currCorrds.Item1 >= _nodeXCount || currCorrds.Item2< 0 || currCorrds.Item2 >= _nodeYCount) continue;
                
                int currIndex;
                if (_nodeXCount > _nodeYCount)
                    currIndex = currCorrds.Item1  + currCorrds.Item2 * _d;
                else currIndex = currCorrds.Item2 + currCorrds.Item1  * _d;
                if(_visited[currIndex]) continue;

                if (!_nodes[currIndex].Node.IsAccessible)
                {
                    _nodesIDs[currIndex] = new ASNodeIslandIDBufferComponent() { IslandID = _currentIslandID };

                    continue;
                }
                
                _visited[currIndex] = true;
                _nodesIDs[currIndex] = new ASNodeIslandIDBufferComponent() { IslandID = _currentIslandID };

                nodeQueue.Enqueue((currCorrds.Item1 + 1, currCorrds.Item2));
                nodeQueue.Enqueue((currCorrds.Item1, currCorrds.Item2 + 1));
                nodeQueue.Enqueue((currCorrds.Item1 - 1, currCorrds.Item2));
                nodeQueue.Enqueue((currCorrds.Item1 , currCorrds.Item2 -1));
            }
        }
    }
}