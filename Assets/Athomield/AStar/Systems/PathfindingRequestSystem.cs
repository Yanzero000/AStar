using Unity.Burst;
using Unity.Entities;
using Unity.Transforms;
using Unity.Collections;

namespace Athomield.AStar
{
    partial struct PathfindingRequestSystem : ISystem
    {
        ComponentLookup<ASPathfindingRequester> AllRequesters;
        ComponentLookup<LocalTransform> AllLocalTransforms;
        ComponentLookup<ASPathfindingResult> AllPathfindingResults;

        [BurstCompile]
        public void OnCreate(ref SystemState state)
        {
            AllRequesters = state.GetComponentLookup<ASPathfindingRequester>();
            AllPathfindingResults = state.GetComponentLookup<ASPathfindingResult>(true);
            AllLocalTransforms = state.GetComponentLookup<LocalTransform>(true);
        }

        [BurstCompile]
        public void OnUpdate(ref SystemState state)
        {
            AllRequesters.Update(ref state);
            AllLocalTransforms.Update(ref state);
            AllPathfindingResults.Update(ref state);
            
            EntityCommandBuffer ecb = new EntityCommandBuffer(Allocator.Temp);
            
            DynamicBuffer<ASPathfindingOperationsBuffer> operationsQueue = SystemAPI.GetSingletonBuffer<ASPathfindingOperationsBuffer>();
            DynamicBuffer<ASNodeIslandIDBufferComponent> nodeIslandIDs = SystemAPI.GetSingletonBuffer<ASNodeIslandIDBufferComponent>();
            DynamicBuffer<ASGridNodesBufferComponent> nodes = SystemAPI.GetSingletonBuffer<ASGridNodesBufferComponent>();

            ASPathfindingParameters pathfindingParameters = new ASPathfindingParameters();
            foreach (var (grid, gridLocalTransform, pathfindingParams) in SystemAPI
                         .Query<RefRO<ASGrid>, RefRO<LocalTransform>, RefRO<ASPathfindingParameters>>())
            {
                pathfindingParameters = pathfindingParams.ValueRO;
                
                int d = grid.ValueRO.NodeXCount > grid.ValueRO.NodeYCount ? grid.ValueRO.NodeXCount : grid.ValueRO.NodeYCount;
                
                if (grid.ValueRO.DifferentIslandsPolicy == DifferentIslandsPolicy.DontPath)
                {
                    if (nodeIslandIDs.Length < nodes.Length) return;
                }

                foreach (var (requester, localTransform, entity) in SystemAPI
                             .Query<RefRW<ASPathfindingRequester>, RefRO<LocalTransform>>().WithEntityAccess())
                {
                    if (!requester.ValueRO.RequestGiven)
                    {
                        if (grid.ValueRO.DifferentIslandsPolicy == DifferentIslandsPolicy.DontPath)
                        {
                            ASNode startNode = GridUtility.WorldPosToNode(localTransform.ValueRO.Position, grid.ValueRO,
                                gridLocalTransform.ValueRO, nodes);
                        
                            ASNode targetNode = GridUtility.WorldPosToNode(requester.ValueRO.Destination, grid.ValueRO,
                                gridLocalTransform.ValueRO, nodes);

                            int startIndex = 0;
                            if (grid.ValueRO.NodeXCount > grid.ValueRO.NodeYCount)
                                startIndex = startNode.X + startNode.Y * d;
                            else startIndex = startNode.Y + startNode.X * d;
                        
                            int targetIndex = 0;
                            if (grid.ValueRO.NodeXCount > grid.ValueRO.NodeYCount)
                                targetIndex = targetNode.X + targetNode.Y * d;
                            else targetIndex = targetNode.Y + targetNode.X * d;

                            if (nodeIslandIDs[startIndex].IslandID != nodeIslandIDs[targetIndex].IslandID)
                            {
                                requester.ValueRW.RequestGiven = true;
                                continue;
                            }
                        }

                        bool entityHasRequest = false;
                        for (int i = 0; i < operationsQueue.Length; i++)
                        {
                            if (operationsQueue[i].RequestingAgentEntity == entity)
                            {
                                operationsQueue[i] = new ASPathfindingOperationsBuffer()
                                {
                                    RequestingAgentEntity = entity,
                                    Operation = new ASPathfindingOperation()
                                    {
                                        StartPoint = localTransform.ValueRO.Position,
                                        TargetPoint = requester.ValueRO.Destination
                                    }
                                };
                                entityHasRequest = true;
                                break;
                            }
                        }

                        if (!entityHasRequest)
                        {
                            operationsQueue.Add(new ASPathfindingOperationsBuffer()
                            {
                                RequestingAgentEntity = entity,
                                Operation = new ASPathfindingOperation()
                                {
                                    StartPoint = localTransform.ValueRO.Position,
                                    TargetPoint = requester.ValueRO.Destination
                                }
                            });
                        }

                        requester.ValueRW.RequestGiven = true;
                    }
                }
            }

            int k = 0;
            
            while (k < pathfindingParameters.MaxPathfindingOpsPerFrame && operationsQueue.Length > 0)
            {
                ASPathfindingRequester requester = AllRequesters[operationsQueue[0].RequestingAgentEntity];

                if (SystemAPI.Exists(requester.RequestEntity))
                {               
                    ASPathfindingResult result = AllPathfindingResults[requester.RequestEntity];
                    if (!result.FinishedSearch)
                    {
                        ecb.SetComponent(requester.RequestEntity, new ASPathfindingResult());
                        ecb.SetComponent(requester.RequestEntity, new ASPathfindingOperation() { StartPoint = AllLocalTransforms[operationsQueue[0].RequestingAgentEntity].Position, TargetPoint = requester.Destination });
                    }
                }
                else
                {
                    Entity e = state.EntityManager.CreateEntity();
                    requester.RequestEntity = e;

                    ecb.AddComponent<ASPathfindingResult>(e);
                    ecb.AddComponent<ASPathfindingOperation>(e, new ASPathfindingOperation() { StartPoint = AllLocalTransforms[operationsQueue[0].RequestingAgentEntity].Position, TargetPoint = requester.Destination });

                    ecb.AddBuffer<ASPathBufferComponent>(e);
                }

                AllRequesters[operationsQueue[0].RequestingAgentEntity] = requester;

                operationsQueue.RemoveAt(0);
                k++;
            }

            ecb.Playback(state.EntityManager);
            ecb.Dispose();
        }
    }

}