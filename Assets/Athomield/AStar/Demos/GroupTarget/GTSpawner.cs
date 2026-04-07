using System.Collections;
using System.Collections.Generic;
using UnityEngine;
using Unity.Entities;
using Unity.Physics;
using Unity.Collections;
using Unity.Mathematics;
using Unity.Transforms;

namespace Athomield.AStar.Demos
{
    public struct GTAgentPrefabComponent : IComponentData
    {
        public Entity Value;
    }

    public class GTSpawner : MonoBehaviour
    {
        public GameObject mAgentPrefab;

        public class GTSpawnerBaker : Baker<GTSpawner>
        {
            public override void Bake(GTSpawner authoring)
            {
                var entity = GetEntity(TransformUsageFlags.WorldSpace);
                var agentEntity = GetEntity(authoring.mAgentPrefab, TransformUsageFlags.Dynamic);

                var prefCom = new GTAgentPrefabComponent()
                {
                    Value = agentEntity,
                };

                AddComponent(entity, prefCom);
            }
        }
    }
}