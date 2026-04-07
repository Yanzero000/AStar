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
    public class ASPenaltyAuthoring : MonoBehaviour
    {
        public int Penalty;
        public class ASPenaltyBaker : Baker<ASPenaltyAuthoring>
        {
            public override void Bake(ASPenaltyAuthoring authoring)
            {
                var entity = GetEntity(TransformUsageFlags.Dynamic);

                AddComponent(entity, new ASPenalty() { PenaltyValue = authoring.Penalty });
            }
        }
    }
}