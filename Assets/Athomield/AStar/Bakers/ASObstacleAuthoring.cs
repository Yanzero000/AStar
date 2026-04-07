using System.Collections;
using System.Collections.Generic;
using UnityEngine;
using Unity.Entities;
using Unity.Physics;
using Unity.Collections;
using Unity.Mathematics;
using Unity.Transforms;


namespace Athomield.AStar
{
    public class ASObstacleAuthoring : MonoBehaviour
    {
        public int PenaltyOnObstacle;
        
        public class ASObstacleBaker : Baker<ASObstacleAuthoring>
        {
            public override void Bake(ASObstacleAuthoring authoring)
            {
                var entity = GetEntity(TransformUsageFlags.Dynamic);

                AddComponent(entity, new ASObstacle()
                {
                    PenaltyOnObstacleValue = authoring.PenaltyOnObstacle
                });
            }
        }
    }
}