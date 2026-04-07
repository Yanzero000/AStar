using Unity.Burst;
using Unity.Collections;
using Unity.Collections.LowLevel.Unsafe;
using Unity.Entities;
using Unity.Jobs;
using Unity.Mathematics;
//using UnityEngine;
using Unity.Transforms;

namespace Athomield.AStar
{
    partial struct PathfindingSystem : ISystem
    {
        private EntityTypeHandle EntityTypeHandle;

        [NativeDisableContainerSafetyRestriction, ReadOnly]
        public ComponentLookup<ASPathfindingOperation> SystemAllOperations;

        [NativeDisableContainerSafetyRestriction]
        public ComponentLookup<ASPathfindingResult> SystemAllResults;

        [NativeDisableContainerSafetyRestriction]
        public BufferLookup<ASPathBufferComponent> SystemAllPathPoints;

        [NativeDisableContainerSafetyRestriction]
        public BufferLookup<ASGridNodesBufferComponent> SystemAllGridNodes;

        [BurstCompile]
        public void OnCreate(ref SystemState state)
        {
            EntityTypeHandle = SystemAPI.GetEntityTypeHandle();
            SystemAllOperations = state.GetComponentLookup<ASPathfindingOperation>(true);
            SystemAllResults = state.GetComponentLookup<ASPathfindingResult>(true);
            SystemAllPathPoints = state.GetBufferLookup<ASPathBufferComponent>(true);

            //SystemAllGrids = state.GetComponentLookup<ASGrid>(true);
            SystemAllGridNodes = state.GetBufferLookup<ASGridNodesBufferComponent>();

            NativeArray<ComponentType> types = new NativeArray<ComponentType>(2, Allocator.Temp);
            types[0] = ComponentType.ReadOnly<ASPathfindingResult>();
            types[1] = ComponentType.ReadOnly<ASPathfindingOperation>();

            types.Dispose();
        }
        
        [BurstCompile]
        public void OnUpdate(ref SystemState state)
        {
            SystemAllPathPoints.Update(ref state);
            SystemAllResults.Update(ref state);
            SystemAllPathPoints.Update(ref state);

            //SystemAllGrids.Update(ref state);
            SystemAllGridNodes.Update(ref state);

            EntityTypeHandle.Update(ref state);

            NativeArray<ComponentType> types = new NativeArray<ComponentType>(2, Allocator.Temp);
            types[0] = ComponentType.ReadOnly<ASPathfindingResult>();
            types[1] = ComponentType.ReadOnly<ASPathfindingOperation>();
            
            var query = state.GetEntityQuery(types);
            
            //Debug.LogError("Heryyy " + query.ToEntityArray(Allocator.Temp).Length);

            var chunks = query.ToArchetypeChunkArray(Allocator.Temp);
            foreach (var (grid, gridLocalTransform, gridEntity) in SystemAPI.Query<ASGrid, LocalTransform>().WithEntityAccess())
            {
                NativeArray<ASGridNodesBufferComponent> nodesBufferComponents = SystemAllGridNodes[gridEntity].ToNativeArray(Allocator.Temp);
                NativeArray<ASNode> nodes = new NativeArray<ASNode>(nodesBufferComponents.Length, Allocator.TempJob);

                for (int i = 0; i < nodesBufferComponents.Length; i++)
                {
                    nodes[i] = nodesBufferComponents[i].Node;
                }
                

                //Debug.LogError("grid found");
                foreach (var archetypeChunk in chunks)
                {
                    //Debug.LogError("chunkis found");

                    JobHandle jh = Process(archetypeChunk,  grid, gridLocalTransform, nodes, new JobHandle(), SystemAllGridNodes[gridEntity]);

                    jh.Complete();
                }

                nodesBufferComponents.Dispose();
                nodes.Dispose();
            }

            types.Dispose();
            chunks.Dispose();
        }

        private JobHandle Process(in ArchetypeChunk _chunk, in ASGrid _grid, in LocalTransform _gridLocalTransform, NativeArray<ASNode> _nodes , JobHandle _inputDeps, DynamicBuffer<ASGridNodesBufferComponent> _originalNodes)
        {
            NativeArray<ASNode> newN = new NativeArray<ASNode>(_nodes.Length, Allocator.TempJob);
            NativeArray<ASNode>.Copy(_nodes, newN);
            
            ASRunParallelSearch searchJob =
                new ASRunParallelSearch()
                {
                    OperationEntities = _chunk.GetNativeArray(EntityTypeHandle),
                    JobAllOperations = SystemAllOperations,
                    JobAllResults = SystemAllResults,
                    JobAllPathPoints = SystemAllPathPoints,
                    JobNodes = newN,
                    JobGrid = _grid,
                    JobGridLocalTransform = _gridLocalTransform,
                    //OriginalNodes = _originalNodes
                };

            return searchJob.Schedule(_chunk.Count, 2, _inputDeps);
        }
    }

    [BurstCompile(CompileSynchronously = true)]
    public struct ASRunParallelSearch : IJobParallelFor
    {
        [ReadOnly]
        public NativeArray<Entity> OperationEntities;

        [NativeDisableContainerSafetyRestriction, ReadOnly]
        public ComponentLookup<ASPathfindingOperation> JobAllOperations;

        [NativeDisableContainerSafetyRestriction]
        public ComponentLookup<ASPathfindingResult> JobAllResults;

        [NativeDisableContainerSafetyRestriction]
        public BufferLookup<ASPathBufferComponent> JobAllPathPoints;

        [NativeDisableParallelForRestriction, DeallocateOnJobCompletion]
        public NativeArray<ASNode> JobNodes;

        public ASGrid JobGrid;
        //[NativeDisableContainerSafetyRestriction]
        //public DynamicBuffer<ASGridNodesBufferComponent> OriginalNodes;
        public LocalTransform JobGridLocalTransform;
        
        public void Execute(int index)
        {
            Entity e = OperationEntities[index];
            ASPathfindingResult res = JobAllResults[e];
            if (!res.FinishedSearch)
            {
                ASParallelSearch parallelSearch = new ASParallelSearch()
                {
                    OperationEntity = e,
                    AllOperations = JobAllOperations,
                    AllResults = JobAllResults,
                    AllPathPoints = JobAllPathPoints,
                    Nodes = JobNodes,
                    Grid = JobGrid,
                    GridLocalTransform = JobGridLocalTransform,
                    //OriginalNodes = OriginalNodes

                };

                parallelSearch.Execute();
            }
        }
    }

    public struct ASParallelSearch
    {
        public Entity OperationEntity;

        public ComponentLookup<ASPathfindingOperation> AllOperations;
        public ComponentLookup<ASPathfindingResult> AllResults;
        public BufferLookup<ASPathBufferComponent> AllPathPoints;

        [NativeDisableContainerSafetyRestriction, DeallocateOnJobCompletion]
        public NativeHashSet<ASNode> closedNodes;

        [NativeDisableContainerSafetyRestriction, DeallocateOnJobCompletion]
        public NativeMinHeap<ASNode> openNodes;

        //[NativeDisableContainerSafetyRestriction]
        //public DynamicBuffer<ASGridNodesBufferComponent> OriginalNodes;
        
        public ASGrid Grid;
        public LocalTransform GridLocalTransform;
        [NativeDisableContainerSafetyRestriction,DeallocateOnJobCompletion] public NativeArray<ASNode> Nodes;
        [NativeDisableContainerSafetyRestriction,DeallocateOnJobCompletion] public NativeArray<ASNode> NewNodes;

        public void Execute()
        {
            NewNodes = new NativeArray<ASNode>(Nodes.Length, Allocator.Temp);
            NativeArray<ASNode>.Copy(Nodes, NewNodes);
            
            /*for (int i = 0; i < OriginalNodes.Length; i++)
            {
                ASNode no = OriginalNodes[i].Node;
                no.Explored = false;
                OriginalNodes[i] = new ASGridNodesBufferComponent()
                {
                    Node = no
                };
            }*/

            ASPathfindingOperation operation = AllOperations[OperationEntity];
            ASPathfindingResult operationResult = AllResults[OperationEntity];
            DynamicBuffer<ASPathBufferComponent> pathBuffer = AllPathPoints[OperationEntity];

            operationResult.PathFound = false;
            operationResult.FinishedSearch = false;

            ASNode startNode = GridUtility.WorldPosToNode(operation.StartPoint, Grid, GridLocalTransform, NewNodes);
            ASNode targetNode = GridUtility.WorldPosToNode(operation.TargetPoint, Grid, GridLocalTransform, NewNodes);
            ASNode closestNode = new ASNode();
            int closestNodeDistFromGoal = int.MaxValue;
            bool targetFound = false;
            
            if (!targetNode.IsAccessible)
            {
                ASNode newTargetNode = new ASNode();

                if (ExpandInaccessibleBFS(ref newTargetNode, targetNode, startNode, Grid, NewNodes))
                {
                    targetNode = newTargetNode;
                }
                else
                {
                    operationResult.PathFound = false;
                    operationResult.FinishedSearch = true;
                    AllResults[OperationEntity] = operationResult;
                    return;
                }
            }

            openNodes = new NativeMinHeap<ASNode>(Grid.NodeXCount * Grid.NodeYCount, Allocator.Temp) { };
            closedNodes = new NativeHashSet<ASNode>(0, Allocator.Temp);
            openNodes.Add(startNode);

            int d = Grid.NodeXCount > Grid.NodeYCount ? Grid.NodeXCount : Grid.NodeYCount;

            while (openNodes.Length > 0)
            {
                ASNode currentNode = openNodes.PopFirstItem();

                //Debug.LogError("Target " + targetNode.X.ToString() + ", " + targetNode.Y.ToString() + " ||" + " Current " + currentNode.X.ToString() + ", " + currentNode.Y.ToString() + " ++ G : " + currentNode.GCost.ToString() + " H : " + currentNode.HCost.ToString() + " F : " + GridUtility.NodeFCost(currentNode));

                closedNodes.Add(currentNode);

                if (currentNode.X == targetNode.X && currentNode.Y == targetNode.Y)
                {
                    operationResult.PathFound = true;
                    operationResult.FinishedSearch = true;

                    RetracePath(startNode, currentNode, Grid, GridLocalTransform, NewNodes, pathBuffer, OperationEntity);
                    targetFound = true;
 
                    break;
                }

                int currNodeDistanceFromGoal = GridUtility.NodeDistance(currentNode, targetNode);
                
                if (currNodeDistanceFromGoal < closestNodeDistFromGoal)
                {
                    closestNodeDistFromGoal = currNodeDistanceFromGoal;
                    closestNode = currentNode;
                }

                NativeArray<int2> neighboursOffsetIndecies = GridUtility.NodePossibleNeighbours(Allocator.Temp);

                foreach (int2 neighbourIndexOffset in neighboursOffsetIndecies)
                {
                    if (neighbourIndexOffset.x + currentNode.X < 0 || neighbourIndexOffset.x + currentNode.X >= Grid.NodeXCount || neighbourIndexOffset.y + currentNode.Y < 0 || neighbourIndexOffset.y + currentNode.Y >= Grid.NodeYCount) continue;

                    int neighbourIndex;
                    if (Grid.NodeXCount > Grid.NodeYCount)
                        neighbourIndex = neighbourIndexOffset.x + currentNode.X + ((neighbourIndexOffset.y + currentNode.Y) * d);
                    else neighbourIndex = neighbourIndexOffset.y + currentNode.Y + ((neighbourIndexOffset.x + currentNode.X) * d);

                    ASNode neighbour = NewNodes[neighbourIndex];

                    bool neighbourInClosed = false;
                    foreach (ASNode closedNodeItem in closedNodes) //check if neighbour in closed nodes
                    {
                        if (closedNodeItem.X == neighbour.X && closedNodeItem.Y == neighbour.Y)
                        {
                            neighbourInClosed = true;
                        }
                    }

                    if (!neighbour.IsAccessible || neighbourInClosed)
                        continue;

                    int movementCost = currentNode.GCost + GridUtility.NodeDistance(currentNode, neighbour) + neighbour.Penalty;

                    if (movementCost < neighbour.GCost || !openNodes.Contains(neighbour))
                    {
                        neighbour.GCost = movementCost;
                        neighbour.HCost = GridUtility.NodeDistance(neighbour, targetNode);

                        int currentNodeIndex;
                        if (Grid.NodeXCount > Grid.NodeYCount)
                            currentNodeIndex = currentNode.X + currentNode.Y * d;
                        else currentNodeIndex = currentNode.Y + currentNode.X * d;
                        
                        /*ASNode no = OriginalNodes[currentNodeIndex].Node;
                        no.Explored = true;
                        OriginalNodes[currentNodeIndex] = new ASGridNodesBufferComponent()
                        {
                            Node = no
                        };*/
                        
                        neighbour.PreviousNodeIndex = currentNodeIndex;

                        //Update the openNodes values with new GCost and HCost values
                        for (int i = 0; i < openNodes.Length; i++)
                        {
                            if (openNodes.Items[i].Equals(neighbour))
                            {
                                int nodeHeapIndex = openNodes.Items[i].HeapIndex;
                                neighbour.HeapIndex = nodeHeapIndex;
                                openNodes.SetItemAt (neighbour, i);
                                break;
                            }
                        }

                        if (!openNodes.Contains(neighbour))
                        {
                            openNodes.Add(neighbour);
                        }
                        else
                        {
                            openNodes.UpdateItem(neighbour);
                        }
                        
                        NewNodes[neighbourIndex] = neighbour;
                    }
                }

                neighboursOffsetIndecies.Dispose();
            }

            if (!targetFound)
            {
                //Debug.LogError("Target Not Found");
                operationResult.PathFound = true;
                operationResult.FinishedSearch = true;

                RetracePath(startNode, closestNode, Grid, GridLocalTransform, NewNodes, pathBuffer, OperationEntity);
            }

            AllResults[OperationEntity] = operationResult;
        }

        void RetracePath(ASNode _startNode, ASNode _targetNode, ASGrid _grid, LocalTransform _gridLocalTransform, NativeArray<ASNode> _nodes, DynamicBuffer<ASPathBufferComponent> _pathPoints, Entity _agentEntity)
        {
            _pathPoints.Clear();

            ASNode pathCursor = _targetNode;
            //Debug.LogError(_targetNode.PreviousNodeIndex.ToString());

            NativeList<ASNode> pathNodes = new NativeList<ASNode>(Allocator.Temp);

            while (!(pathCursor.X == _startNode.X && pathCursor.Y == _startNode.Y))
            {
                pathNodes.Add(pathCursor);
                pathCursor = _nodes[pathCursor.PreviousNodeIndex];
            }

            /*NativeList<ASNode> optPathNodes = new NativeList<ASNode>(Allocator.Temp);
            float2 oldDirection = float2.zero;
            optPathNodes.Add(pathNodes[0]);
            
            for (int i = 1; i < pathNodes.Length; i++)
            {
                float2 newDirection = new float2(pathNodes[i - 1].X - pathNodes[i].X, pathNodes[i - 1].Y - pathNodes[i].Y);

                if (math.dot(newDirection, oldDirection) != 1)
                {
                    optPathNodes.Add(pathNodes[i]);
                }
                oldDirection = newDirection;
            }*/

            for (int i = pathNodes.Length - 1; i >= 0; i--)
            {
                //Debug.LogError(i.ToString());
                _pathPoints.Add(new ASPathBufferComponent() { Point = GridUtility.GridCoordsToWorld(pathNodes[i].X, pathNodes[i].Y, _grid, _gridLocalTransform) });
            }

            _pathPoints.Add(new ASPathBufferComponent() { Point = AllOperations[_agentEntity].TargetPoint });
        }
        
        bool ExpandInaccessibleBFS(ref ASNode _closestNode, ASNode _targetNode, ASNode _startingNode, ASGrid _grid, NativeArray<ASNode> _nodes)
        {
            int d = Grid.NodeXCount > Grid.NodeYCount ? Grid.NodeXCount : Grid.NodeYCount;
            NativeArray<bool> visited = new NativeArray<bool>(_grid.NodeXCount * _grid.NodeYCount, Allocator.Temp);

            NativeQueue<(int,int)> nodeQueue = new NativeQueue<(int,int)>(Allocator.Temp);
            nodeQueue.Enqueue((_targetNode.X,_targetNode.Y));

            bool foundClosestTarget = false;
            int closestDistance = int.MaxValue;

            while (nodeQueue.Count > 0)
            {
                (int, int) currCorrds = nodeQueue.Dequeue();
                
                int currIndex;
                if (_grid.NodeXCount > _grid.NodeYCount)
                    currIndex = currCorrds.Item1  + currCorrds.Item2 * d;
                else currIndex = currCorrds.Item2 + currCorrds.Item1  * d;
                
                if (currCorrds.Item1 < 0 || currCorrds.Item1 >= _grid.NodeXCount || currCorrds.Item2< 0 || currCorrds.Item2 >= _grid.NodeYCount || GridUtility.NodeDistance(_targetNode,_nodes[currIndex]) > _grid.TargetInaccessibleSearchTolerance * 10) continue;
                
                if(visited[currIndex]) continue;

                if (_nodes[currIndex].IsAccessible)
                {
                    foundClosestTarget = true;
                    int dist = GridUtility.NodeDistance(_startingNode, _nodes[currIndex]);
                    if ( dist < closestDistance)
                    {
                        _closestNode = _nodes[currIndex];
                        closestDistance = dist;
                    }
                    continue;
                }
                
                visited[currIndex] = true;

                nodeQueue.Enqueue((currCorrds.Item1 + 1, currCorrds.Item2));
                nodeQueue.Enqueue((currCorrds.Item1, currCorrds.Item2 + 1));
                nodeQueue.Enqueue((currCorrds.Item1 - 1, currCorrds.Item2));
                nodeQueue.Enqueue((currCorrds.Item1 , currCorrds.Item2 - 1));
            }

            return foundClosestTarget;
        }
    }
}