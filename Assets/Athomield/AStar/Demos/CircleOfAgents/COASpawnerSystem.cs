using Unity.Burst;
using Unity.Entities;
using Unity.Transforms;
using UnityEngine;
using Unity.Mathematics;
using Unity.Collections;
using Unity.Rendering;
using KNN;
using KNN.Jobs;
using Unity.Jobs;
using Unity.Physics;

namespace Athomield.AStar.Demos
{
    [RequireMatchingQueriesForUpdate]
    partial struct COASpawnerSystem : ISystem
    {
        bool hasSpawned;

        //[BurstCompile]
        public void OnUpdate(ref SystemState state)
        {

            /*foreach (var (agent, pathFollower, agentAvoidance, agentEntity) in SystemAPI.Query<RefRW<ASAgent>, RefRW<ASPathFollower>, RefRW<ASAvoidanceAgent>>().WithEntityAccess())
            {
                if (pathFollower.ValueRO.DestinationReached)
                {
                    ecb.RemoveComponent<ASPathBufferComponent>(agentEntity);
                    ecb.RemoveComponent<ASAvoidanceAgent>(agentEntity);

                    Debug.LogError("rEMOVD");
                }
            }*/

            if (hasSpawned)
            {
                return;
            }

            EntityCommandBuffer ecb = new EntityCommandBuffer(Allocator.Temp);

            Entity agentPrefab = Entity.Null;

            foreach(var agentPrefHolder in SystemAPI.Query<AgentPrefabComponent>())
            {
                agentPrefab = agentPrefHolder.Value;
            }

            if (agentPrefab == Entity.Null)
            {
                ecb.Dispose();
                return;
            }

            ASAgent ag = state.EntityManager.GetComponentData<ASAgent>(agentPrefab);
            ag.IgnoreAvoidanceWhenDestReached = true;
            ecb.SetComponent(agentPrefab, ag);

            hasSpawned = true;
            NativeArray<int> distances = new NativeArray<int>(4, Allocator.Temp);
            NativeArray<int> numbers = new NativeArray<int>(4, Allocator.Temp);

            distances[0] = 25;
            numbers[0] = 75;

            distances[1] = 26;
            numbers[1] = 80;

            distances[2] = 27;
            numbers[2] = 85;

            distances[3] = 28;
            numbers[3] = 90;

            for (int j = 0; j < distances.Length; j++)
            {
                for (int i = 0; i < numbers[j]; i++)
                {
                    float ang = (math.PI * 2) / numbers[j] * i;
                    ang = math.degrees(ang);
                    ang = ang < 0 ? ang + 360 : ang;
                    Debug.LogError(ang.ToString());
                    float3 newColor = new(ang / 360, 1, 1);
                    
                    Color rgbColor = Color.HSVToRGB(newColor.x, newColor.y, newColor.z);
                    rgbColor.a = 1;

                    float3 spawnPos = new float3(math.cos((math.PI * 2) / numbers[j] * i) * distances[j], 1, math.sin((math.PI * 2) / numbers[j] * i) *  distances[j]); 

                    LocalTransform locTransform = new LocalTransform()
                    {
                        Position = spawnPos,
                        Rotation = quaternion.LookRotationSafe(-spawnPos, math.up()),
                        Scale = 1
                    };

                    ASPathfindingRequester requester = new ASPathfindingRequester()
                    {
                        Destination = spawnPos + (locTransform.Forward() *  distances[j] * 2),
                        RequestEntity = Entity.Null,
                        RequestGiven = false,
                    };

                    URPMaterialPropertyBaseColor color = new URPMaterialPropertyBaseColor()
                    {
                        Value = new float4(rgbColor.r, rgbColor.g, rgbColor.b, rgbColor.a)
                    };

                    //SetComponent(agentEntity, locTransform);
                    //SetComponent(agentEntity, requester);

                    Entity e = ecb.Instantiate(agentPrefab);
                    ecb.SetComponent(e, locTransform);
                    ecb.SetComponent(e, requester);
                    ecb.AddComponent(e, color);
                }

            }
            
            distances.Dispose();
            numbers.Dispose();

            ecb.Playback(state.EntityManager);
            ecb.Dispose();
        }

    }

}