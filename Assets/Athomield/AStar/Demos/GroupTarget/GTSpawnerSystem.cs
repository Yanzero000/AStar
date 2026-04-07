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
    partial struct GTSpawnerSystem : ISystem
    {
        bool hasSpawned;

        //[BurstCompile]
        public void OnUpdate(ref SystemState state)
        {
            if (hasSpawned)
            {
                return;
            }

            EntityCommandBuffer ecb = new EntityCommandBuffer(Allocator.Temp);

            Entity agentPrefab = Entity.Null;


            foreach(var agentPrefHolder in SystemAPI.Query<GTAgentPrefabComponent>())
            {
                agentPrefab = agentPrefHolder.Value;
            }

            if (agentPrefab == Entity.Null)
            {
                ecb.Dispose();
                return;
            }

            Entity sphere = SystemAPI.GetSingletonEntity<ASTestSphere>();

            ASAgent ag = state.EntityManager.GetComponentData<ASAgent>(agentPrefab);
            //ag.IgnoreAvoidanceWhenDestReached = true;
            ag.StoppingDistance = 3;
            ecb.SetComponent(agentPrefab, ag);

            hasSpawned = true;
            NativeArray<int> distances = new NativeArray<int>(2, Allocator.Temp);
            NativeArray<int> numbers = new NativeArray<int>(2, Allocator.Temp);

            distances[0] = 10;
            numbers[0] = 20;
            
            distances[1] = 11;
            numbers[1] = 20;  

            for (int j = 0; j < distances.Length; j++)
            {
                for (int i = 0; i < numbers[j]; i++)
                {
                    float ang = (math.PI * 2) / numbers[j] * i;
                    ang = math.degrees(ang);
                    ang = ang < 0 ? ang + 360 : ang;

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

                    ASConstantTargetFollower targetFollower = new ASConstantTargetFollower()
                    {
                        Target = sphere,
                    };

                    Entity e = ecb.Instantiate(agentPrefab);
                    ecb.SetComponent(e, locTransform);
                    ecb.SetComponent(e, requester);
                    ecb.AddComponent(e, color);
                    ecb.AddComponent(e, targetFollower);
                }

            }
            
            distances.Dispose();
            numbers.Dispose();

            ecb.Playback(state.EntityManager);
            ecb.Dispose();
        }

    }

}