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
    public struct AgentPrefabComponent : IComponentData
    {
        public Entity Value;
    }

    public class COASpawner : MonoBehaviour
    {
        public GameObject mAgentPrefab;

        public class COASpawnerBaker : Baker<COASpawner>
        {
            public override void Bake(COASpawner authoring)
            {

                var entity = GetEntity(TransformUsageFlags.WorldSpace);
                var agentEntity = GetEntity(authoring.mAgentPrefab, TransformUsageFlags.Dynamic);

                var prefCom = new AgentPrefabComponent()
                {
                    Value = agentEntity,
                };

                AddComponent(entity, prefCom);
            }
        }
    }
}