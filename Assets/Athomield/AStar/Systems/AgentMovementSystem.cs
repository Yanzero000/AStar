using Unity.Burst;
using Unity.Entities;
using Unity.Transforms;
//using UnityEngine;
using Unity.Mathematics;
using Unity.Collections;
using Unity.Rendering;
using KNN;
using KNN.Jobs;
using Unity.Jobs;
using Unity.Physics;
using UnityEngine;

namespace Athomield.AStar
{ 
    partial struct AgentMovementSystem : ISystem
    {
        public ComponentLookup<ASPathfindingResult> AllResults;
        public BufferLookup<ASPathBufferComponent> AllPathPoints;
        public ComponentLookup<ASConstantTargetFollower> AllConstantFollowers;

        public ComponentLookup<ASAgent> AllAgents;
        public ComponentLookup<LocalTransform> AllLocalTransforms;
        public ComponentLookup<ASPathFollower> AllPathFollowers;
        public BufferLookup<ASAgentNeighboursBufferComponent> AllAgentsNeighbours;

        [BurstCompile]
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

        [BurstCompile]
        public void OnUpdate(ref SystemState state)
        {
            AllResults.Update(ref state);
            AllPathPoints.Update(ref state);
            AllConstantFollowers.Update(ref state);

            AllAgents.Update(ref state);
            AllLocalTransforms.Update(ref state);
            AllPathFollowers.Update(ref state);
            AllAgentsNeighbours.Update(ref state);

            EntityCommandBuffer ecb = new EntityCommandBuffer(Allocator.Temp);
            NativeList<Entity> allAgents = new NativeList<Entity>(Allocator.Temp);

            EntityQueryBuilder builder = new EntityQueryBuilder(Allocator.Temp).WithAll<PhysicsWorldSingleton>();
            EntityQuery singletonQuery = state.EntityManager.CreateEntityQuery(builder);
            var physicsWorld = singletonQuery.GetSingleton<PhysicsWorldSingleton>().PhysicsWorld;
            
            builder = new EntityQueryBuilder(Allocator.Temp).WithAll<ASGrid>();
            EntityQuery gridQuery = state.EntityManager.CreateEntityQuery(builder);
            var grid = gridQuery.GetSingleton<ASGrid>();

            singletonQuery.Dispose();
            gridQuery.Dispose();

            foreach (var (pathfindingRequester, pathFollower, agentEntity) in SystemAPI.Query<RefRW<ASPathfindingRequester>, RefRW<ASPathFollower>>().WithAll<ASPathBufferComponent>().WithEntityAccess())
            {
                allAgents.Add(agentEntity);

                if (pathfindingRequester.ValueRO.RequestEntity != Entity.Null && SystemAPI.Exists(pathfindingRequester.ValueRO.RequestEntity))
                {
                    ASPathfindingResult reqResult = AllResults[pathfindingRequester.ValueRO.RequestEntity];
                    if (reqResult.FinishedSearch)
                    {
                        if (reqResult.PathFound)
                        {
                            DynamicBuffer<ASPathBufferComponent> reqPathPoints = AllPathPoints[pathfindingRequester.ValueRO.RequestEntity];
                            DynamicBuffer<ASPathBufferComponent> agentPathPoints = state.EntityManager.GetBuffer<ASPathBufferComponent>(agentEntity);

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

                if(AllConstantFollowers.HasComponent(agentEntity))
                {
                    ASConstantTargetFollower constantTargetFollower = AllConstantFollowers[agentEntity];

                    if (constantTargetFollower.Target != Entity.Null && SystemAPI.Exists(constantTargetFollower.Target))
                    {
                        if (AllLocalTransforms.HasComponent(constantTargetFollower.Target))
                        {
                            if(constantTargetFollower.RecalculateOnStationary)
                            {
                                pathfindingRequester.ValueRW.RequestGiven = false;
                                pathfindingRequester.ValueRW.Destination = AllLocalTransforms[constantTargetFollower.Target].Position;

                                constantTargetFollower.TargetLastPosition = AllLocalTransforms[constantTargetFollower.Target].Position;
                                AllConstantFollowers[agentEntity] = constantTargetFollower;
                            }
                            else
                            {
                                if(math.distancesq(AllLocalTransforms[constantTargetFollower.Target].Position, constantTargetFollower.TargetLastPosition) > 0.01f)
                                {
                                    pathfindingRequester.ValueRW.RequestGiven = false;
                                    pathfindingRequester.ValueRW.Destination = AllLocalTransforms[constantTargetFollower.Target].Position;

                                    constantTargetFollower.TargetLastPosition = AllLocalTransforms[constantTargetFollower.Target].Position;
                                    AllConstantFollowers[agentEntity] = constantTargetFollower;
                                }
                            }
                        }
                    }
                }
            }

            foreach (var (agent, pathFollower, agentTransform, pathRequester, agentEntity) in SystemAPI.Query<RefRW<ASAgent>, RefRW<ASPathFollower>, RefRW<LocalTransform>, RefRO<ASPathfindingRequester>>().WithAll<ASPathBufferComponent>().WithAbsent<ASAvoidanceAgent>().WithEntityAccess())
            {
                if (!pathFollower.ValueRO.PathAvailable || pathFollower.ValueRO.DestinationReached) continue;

                if (math.abs(agentTransform.ValueRO.Position.y - agent.ValueRO.Height / 2 ) > 0.001f)
                {
                    agentTransform.ValueRW.Position.y = agent.ValueRO.Height / 2;
                }

                DynamicBuffer<ASPathBufferComponent> agentPath = state.EntityManager.GetBuffer<ASPathBufferComponent>(agentEntity);

                float3 currentPoint = agentPath[pathFollower.ValueRO.TargetIndex].Point;
                currentPoint.y = agent.ValueRO.Height / 2;

                if (pathFollower.ValueRO.TargetIndex != agentPath.Length - 1)
                {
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
                    if (math.distance(currentPoint, agentTransform.ValueRO.Position) < agent.ValueRO.Radius + agent.ValueRO.StoppingDistance)
                    {
                        pathFollower.ValueRW.TargetIndex++;
                    }
                }

                if (pathFollower.ValueRO.TargetIndex > agentPath.Length - 1)
                {
                    pathFollower.ValueRW.DestinationReached = true;
                    continue;
                }

                float3 finalDestinationPoint = pathRequester.ValueRO.Destination;
                finalDestinationPoint.y = agent.ValueRO.Height / 2;

                if (math.distance(finalDestinationPoint, agentTransform.ValueRO.Position) < agent.ValueRO.Radius + agent.ValueRO.StoppingDistance)
                {
                    pathFollower.ValueRW.DestinationReached = true;
                    continue;
                }

                float3 destination = agentPath[pathFollower.ValueRO.TargetIndex].Point;
                destination.y = agent.ValueRO.Height / 2;

                float3 destinationDir = math.normalize(destination - agentTransform.ValueRO.Position);

                agent.ValueRW.CurrentVelocity = destinationDir * agent.ValueRO.MaxSpeed;

                //Prevent Agent from running into obstacles
                var collFilter = new CollisionFilter()
                {
                    BelongsTo = ~0u,
                    CollidesWith = (uint)grid.InaccessibleLMIndex, 
                    GroupIndex = 0
                };

                bool obsAhead = false;

                
                for (int i = 0; i < 1; i++) // was 3
                {
                    float3 offset = agentTransform.ValueRW.Right() * (agent.ValueRO.Radius * 0.00f); //was 0.90
                    float3 currentOffset = -offset + (i * offset);

                    obsAhead = physicsWorld.CastRay(new RaycastInput()
                    {
                        Start = agentTransform.ValueRO.Position - (agentTransform.ValueRO.Up() * agent.ValueRO.Height) + currentOffset,
                        End = agentTransform.ValueRO.Position - (agentTransform.ValueRO.Up() * agent.ValueRO.Height) + (destinationDir * agent.ValueRO.Radius) + currentOffset,
                        Filter = collFilter
                    });

                    if (obsAhead) break;
                }

                if (!obsAhead)
                {
                    agentTransform.ValueRW.Position += agent.ValueRW.CurrentVelocity * SystemAPI.Time.DeltaTime;

                    quaternion destRot = quaternion.LookRotationSafe(destinationDir, agentTransform.ValueRO.Up());
                    float ang = math.angle(destRot, agentTransform.ValueRW.Rotation);

                    if (math.abs(ang) > 0.01f)
                    {
                        float angStep = math.min(ang, math.radians(SystemAPI.Time.DeltaTime * agent.ValueRO.TurnSpeed));
                        agentTransform.ValueRW.Rotation = math.slerp(agentTransform.ValueRW.Rotation, destRot, angStep / ang);
                    }
                }
            }

            //////////////////////////////////////////////////
            int kNeighbours = grid.AvoidanceNeighbours + 1;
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
                return;
            }

            NativeArray<Entity> avAgEnts = avoidanceAgents.ToEntityArray(Allocator.Temp);

            for (int i = 0; i < avAgEnts.Length; i++)
            {
                avoidanceAgentsPositions.Add(AllLocalTransforms[avAgEnts[i]].Position);
            }

            var results = new NativeArray<int>(avoidanceAgentsPositions.Length * kNeighbours, Allocator.TempJob);
            var knnContainer = new KnnContainer(avoidanceAgentsPositions.AsArray(), false, Allocator.TempJob);
            var rebuildJob = new KnnRebuildJob(knnContainer);
            rebuildJob.Schedule().Complete(); 

            var batchQueryJob = new QueryKNearestBatchJob(knnContainer, avoidanceAgentsPositions.AsArray(), results);
            batchQueryJob.ScheduleBatch(avoidanceAgentsPositions.Length, avoidanceAgentsPositions.Length / 32).Complete();

            for (int i = 0; i < avAgEnts.Length; i++)
            {
                Entity e = avAgEnts[i];
                DynamicBuffer<ASAgentNeighboursBufferComponent> neighbours = AllAgentsNeighbours[e];

                neighbours.Clear();

                int n = math.min(kNeighbours, avAgEnts.Length);
                
                for (int j = 0; j < n; j++)
                {
                    Entity otherEntity = avAgEnts[results[i * kNeighbours + j]];
                    if (e != otherEntity)
                    {
                        if(!(AllPathFollowers[otherEntity].DestinationReached && AllAgents[otherEntity].IgnoreAvoidanceWhenDestReached))
                        {
                            neighbours.Add(new ASAgentNeighboursBufferComponent() { Agent = avAgEnts[results[i * kNeighbours + j]] });
                        }
                    }
                }
            }

            foreach (var (agent, pathFollower, agentAvoidance, agentTransform, pathRequester, agentEntity) in SystemAPI.Query<RefRW<ASAgent>, RefRW<ASPathFollower>, RefRW<ASAvoidanceAgent>, RefRW<LocalTransform>, RefRO<ASPathfindingRequester>>().WithAll<ASPathBufferComponent>().WithEntityAccess())
            {
                if (!pathFollower.ValueRO.PathAvailable || pathFollower.ValueRO.DestinationReached) continue;

                if (math.abs(agentTransform.ValueRO.Position.y - agent.ValueRO.Height / 2 ) > 0.001f)
                {
                    agentTransform.ValueRW.Position.y = agent.ValueRO.Height / 2;
                }

                DynamicBuffer<ASAgentNeighboursBufferComponent> agentNeighbours = state.EntityManager.GetBuffer<ASAgentNeighboursBufferComponent>(agentEntity);

                DynamicBuffer<ASPathBufferComponent> agentPath = state.EntityManager.GetBuffer<ASPathBufferComponent>(agentEntity);

                float3 currentPoint = agentPath[pathFollower.ValueRO.TargetIndex].Point;
                currentPoint.y = agent.ValueRO.Height / 2;

                if (pathFollower.ValueRO.TargetIndex != agentPath.Length - 1)
                {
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
                    if (math.distance(currentPoint, agentTransform.ValueRO.Position) < agent.ValueRO.Radius)
                    {
                        pathFollower.ValueRW.TargetIndex++;
                    }
                }

                if (pathFollower.ValueRO.TargetIndex > agentPath.Length - 1)
                {
                    pathFollower.ValueRW.DestinationReached = true;
                    continue;
                }

                float3 finalDestinationPoint = pathRequester.ValueRO.Destination;
                finalDestinationPoint.y = agent.ValueRO.Height / 2;

                if (math.distance(finalDestinationPoint, agentTransform.ValueRO.Position) < agent.ValueRO.Radius + agent.ValueRO.StoppingDistance)
                {
                    pathFollower.ValueRW.DestinationReached = true;
                    continue;
                }

                float3 destination = agentPath[pathFollower.ValueRO.TargetIndex].Point;
                destination.y = agent.ValueRO.Height / 2;

                float2 newVelocity = float2.zero;
                NativeList<ASLine> orcaLines = new NativeList<ASLine>(Allocator.Temp);

                float2 optVel = PathfindingUtility.V2FromV3(math.normalize((destination - agentTransform.ValueRO.Position)));
                
                
                CalculateFinalVelocity(orcaLines, agent.ValueRW, agentAvoidance.ValueRW, agentTransform.ValueRW, destination, agentNeighbours, SystemAPI.Time.DeltaTime, optVel,ref newVelocity);

                float3 newVel3 = new float3(newVelocity.x, 0, newVelocity.y);
                float3 destinationDir = math.normalize(newVel3);

                //Prevent Agent from running into obstacles
                var collFilter = new CollisionFilter()
                {
                    BelongsTo = ~0u,
                    CollidesWith = (uint) grid.InaccessibleLMIndex,
                    GroupIndex = 0
                };

                bool obsAhead = false;

                if (math.length(agent.ValueRO.CurrentVelocity) > 0)
                {
                    for (int i = 0; i < 1; i++) // was 3
                    {
                        float3 offset = agentTransform.ValueRW.Right() * (agent.ValueRO.Radius * 0.0f); //was 0.90f
                        float3 currentOffset = -offset + (i * offset);

                        obsAhead = physicsWorld.CastRay(new RaycastInput()
                        {
                            Start = agentTransform.ValueRO.Position - (agentTransform.ValueRO.Up() * agent.ValueRO.Height) + currentOffset,
                            End = agentTransform.ValueRO.Position - (agentTransform.ValueRO.Up() * agent.ValueRO.Height) + (math.normalize(agent.ValueRW.CurrentVelocity) * agent.ValueRO.Radius) + currentOffset,
                            Filter = collFilter
                        });

                        if (obsAhead) break;
                    }
                }

                if(obsAhead)
                {
                    newVel3 = float3.zero;
                }
                else
                {
                    //agentTransform.ValueRW.Rotation = math.slerp(agentTransform.ValueRO.Rotation, quaternion.LookRotationSafe(destinationDir, agentTransform.ValueRO.Up()), 0.05f);

                    quaternion destRot = quaternion.LookRotationSafe(destinationDir, agentTransform.ValueRO.Up());     

                    float ang = math.angle(destRot, agentTransform.ValueRW.Rotation);

                    if (math.abs(ang) > 0.01f)
                    {
                        float angStep = math.min(ang, math.radians(SystemAPI.Time.DeltaTime * agent.ValueRO.TurnSpeed));
                        agentTransform.ValueRW.Rotation = math.slerp(agentTransform.ValueRW.Rotation, destRot, angStep / ang);
                    }
                }
     
                agentTransform.ValueRW.Position += newVel3 * SystemAPI.Time.DeltaTime;

                agent.ValueRW.CurrentVelocity = newVel3;

                orcaLines.Dispose();
            }

            results.Dispose();
            avoidanceAgentsPositions.Dispose();

            avAgEnts.Dispose();
            knnContainer.Dispose();
            ecb.Playback(state.EntityManager);
            ecb.Dispose();
            allAgents.Dispose();
        }

        bool LineInsideCircle(float _cirlceRadius, float2 _circleCenter, ASLine _line, float _lineLength)
        {
            if(math.distancesq(_circleCenter, _line.Point + _line.Direction * _lineLength) < math.pow(_cirlceRadius, 2))
            {
                return true;
            }

            float radiusSq = math.pow(_cirlceRadius, 2);

            if (math.distancesq(_circleCenter, _line.Point) < radiusSq)
            {
                return true;
            }

            float2 centerToLineStart = _line.Point - _circleCenter;
            float2 directionWLength = _line.Direction * _lineLength;

            float a = math.dot(directionWLength, directionWLength);
            float b = 2 * math.dot(centerToLineStart, directionWLength);
            float c = math.dot(centerToLineStart, centerToLineStart) - radiusSq;

            if (a < float.Epsilon) return false;

            float d = math.pow(b, 2) - 4 * a * c;

            if (d < 0) return false;

            float sqrtD = math.sqrt(d);
            float x1 = (-b - sqrtD) / (2 * a);
            float x2 = (-b + sqrtD) / (2 * a);

            return (x1 <= 1 && x2 >= 0);
        }

        public float2 RotateFloat2(float2 _vector, float _radAngle)
        {
            return new float2(_vector.x * math.cos(_radAngle) - _vector.y * math.sin(_radAngle),
                _vector.x * math.sin(_radAngle) + _vector.y * math.cos(_radAngle));
        }

        void CalculateFinalVelocity(NativeList<ASLine> _orcaLines, ASAgent _agent, ASAvoidanceAgent _avoidanceAgent, LocalTransform _agentLocalTrasnfrom, float3 _currentPathPosition , DynamicBuffer<ASAgentNeighboursBufferComponent> _agentNeighbours,float deltaTime, float2 _optimalVel, ref float2 _newVelocity)
        {
            int numObstLines = _orcaLines.Length;

            float invTimeHorizon = 1.0f / _avoidanceAgent.TimeHorizon;
            
            for (int i = 0; i < _agentNeighbours.Length; ++i)
            {;
                Entity otherAgentEntity = _agentNeighbours[i].Agent;

                float2 relativePosition = PathfindingUtility.V2FromV3(AllLocalTransforms[otherAgentEntity].Position) - PathfindingUtility.V2FromV3(_agentLocalTrasnfrom.Position);

                float2 relativeVelocity = PathfindingUtility.V2FromV3(_agent.CurrentVelocity) - PathfindingUtility.V2FromV3(AllAgents[otherAgentEntity].CurrentVelocity);

                float distSq = math.pow(math.length(relativePosition),2);
                float combinedRadius = _agent.Radius + AllAgents[otherAgentEntity].Radius;
                float combinedRadiusSq = math.pow(combinedRadius,2);

                ASLine line;
                float2 u;

                if (distSq > combinedRadiusSq)
                {
                    float2 w = relativeVelocity - invTimeHorizon * relativePosition;
                    
                    float wLengthSq = math.pow(math.length(w),2);
                    float dotProduct1 = math.dot(w, relativePosition);

                    if (dotProduct1 < 0.0f && math.pow(dotProduct1,2) > combinedRadiusSq * wLengthSq)
                    {
                        float wLength = math.sqrt(wLengthSq);
                        float2 unitW = w / wLength;

                        line.Direction = new float2(unitW.y, -unitW.x);
                        u = (combinedRadius * invTimeHorizon - wLength) * unitW;
                    }
                    else
                    {
                        float leg = math.sqrt(distSq - combinedRadiusSq);

                        if (math.determinant(new float2x2(relativePosition, w)) > 0.0f)
                        {
                            line.Direction = new float2(relativePosition.x * leg - relativePosition.y * combinedRadius, relativePosition.x * combinedRadius + relativePosition.y * leg) / distSq;
                        }
                        else
                        {
                            line.Direction = -new float2(relativePosition.x * leg + relativePosition.y * combinedRadius, -relativePosition.x * combinedRadius + relativePosition.y * leg) / distSq;
                        }

                        float dotProduct2 = math.dot(relativeVelocity, line.Direction);
                        u = dotProduct2 * line.Direction - relativeVelocity;
                    }
                }
                else
                {
                    float invTimeStep = 1.0f / deltaTime;
                    
                    float2 w = relativeVelocity - invTimeStep * relativePosition;

                    float wLength = math.length(w);
                    float2 unitW = w / wLength;

                    line.Direction = new float2(unitW.y, -unitW.x);
                    u = (combinedRadius * invTimeStep - wLength) * unitW;
                }

                line.Point = PathfindingUtility.V2FromV3(_agent.CurrentVelocity) + 0.5f * u;
                _orcaLines.Add(line);
            }

            int lineFail = FindSubOptimalPath(_orcaLines, _agent.MaxSpeed, _optimalVel * _agent.MaxSpeed, false, ref _newVelocity);

            if (lineFail < _orcaLines.Length)
            {
                FindSubOptimalPathWithLines(_orcaLines, numObstLines, lineFail, _agent.MaxSpeed, ref _newVelocity);
            }
        }

        bool FindOptimalPath(NativeList<ASLine> lines, int lineNo, float radius, float2 optVelocity, bool directionOpt, ref float2 result)
        {
            float dotProduct = math.dot(lines[lineNo].Point, lines[lineNo].Direction);
            float discriminant = math.pow(dotProduct,2) + math.pow(radius,2) - math.pow(math.length(lines[lineNo].Point),2);

            if (discriminant < 0.0f)
            {
                return false;
            }

            float sqrtDiscriminant = math.sqrt(discriminant);
            float tLeft = -dotProduct - sqrtDiscriminant;
            float tRight = -dotProduct + sqrtDiscriminant;

            for (int i = 0; i < lineNo; ++i)
            {
                float denominator = math.determinant(new float2x2 (lines[lineNo].Direction, lines[i].Direction));
                float numerator = math.determinant(new float2x2(lines[i].Direction, lines[lineNo].Point - lines[i].Point));

                if (math.abs(denominator) <= 0.00001f)
                {
                    if (numerator < 0.0f)
                    {
                        return false;
                    }

                    continue;
                }

                float t = numerator / denominator;

                if (denominator >= 0.0f)
                {
                    tRight = math.min(tRight, t);
                }
                else
                {
                    tLeft = math.max(tLeft, t);
                }

                if (tLeft > tRight)
                {
                    return false;
                }
            }

            if (directionOpt)
            {
                if (math.dot(optVelocity, lines[lineNo].Direction) > 0.0f)
                {
                    result = lines[lineNo].Point + tRight * lines[lineNo].Direction;
                }
                else
                {
                    result = lines[lineNo].Point + tLeft * lines[lineNo].Direction;
                }
            }
            else
            {
                float t = math.dot(lines[lineNo].Direction, optVelocity - lines[lineNo].Point);

                if (t < tLeft)
                {
                    result = lines[lineNo].Point + tLeft * lines[lineNo].Direction;
                }
                else if (t > tRight)
                {
                    result = lines[lineNo].Point + tRight * lines[lineNo].Direction;
                }
                else
                {
                    result = lines[lineNo].Point + t * lines[lineNo].Direction;
                }
            }

            return true;
        }

        private int FindSubOptimalPath(NativeList<ASLine> lines, float radius, float2 optVelocity, bool directionOpt, ref float2 result)
        {
            if (directionOpt)
            {
                result = optVelocity * radius;
            }
            else if (math.pow(math.length(optVelocity),2) > math.pow(radius,2))
            {
                result = math.normalize(optVelocity) * radius;
            }
            else
            {
                result = optVelocity;
            }

            for (int i = 0; i < lines.Length; ++i)
            {
                if (math.determinant(new float2x2(lines[i].Direction, lines[i].Point - result)) > 0.0f)
                {
                    float2 tempResult = result;
                    if (!FindOptimalPath(lines, i, radius, optVelocity, directionOpt, ref result))
                    {
                        result = tempResult;

                        return i;
                    }
                }
            }

            return lines.Length;
        }

        private void FindSubOptimalPathWithLines(NativeList<ASLine> lines, int numObstLines, int beginLine, float radius, ref float2 result)
        {
            float distance = 0.0f;

            for (int i = beginLine; i < lines.Length; ++i)
            {
                if (math.determinant(new float2x2(lines[i].Direction, lines[i].Point - result)) > distance)
                {
                    NativeList<ASLine> projLines = new NativeList<ASLine> (Allocator.Temp);
                    for (int ii = 0; ii < numObstLines; ++ii)
                    {
                        projLines.Add(lines[ii]);
                    }

                    for (int j = numObstLines; j < i; ++j)
                    {
                        ASLine line;

                        float determinant = math.determinant(new float2x2(lines[i].Direction, lines[j].Direction));

                        if (math.abs(determinant) <= 0.00001f)
                        {
                            if (math.dot(lines[i].Direction, lines[j].Direction) > 0.0f)
                            {
                                continue;
                            }
                            else
                            {
                                line.Point = 0.5f * (lines[i].Point + lines[j].Point);
                            }
                        }
                        else
                        {
                            line.Point = lines[i].Point + (math.determinant(new float2x2(lines[j].Direction, lines[i].Point - lines[j].Point)) / determinant) * lines[i].Direction;
                        }

                        line.Direction = math.normalize(lines[j].Direction - lines[i].Direction);
                        projLines.Add(line);
                    }

                    float2 tempResult = result;
                    if (FindSubOptimalPath(projLines, radius, new float2(-lines[i].Direction.y, lines[i].Direction.x), true, ref result) < projLines.Length)
                    {
                        result = tempResult;
                    }

                    distance = math.determinant(new float2x2(lines[i].Direction, lines[i].Point - result));

                    projLines.Dispose();
                }
            }
        }
    }

}