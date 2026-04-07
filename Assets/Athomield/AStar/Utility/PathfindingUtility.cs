using System.Collections;
using System.Collections.Generic;
using UnityEngine;
using Unity.Mathematics;
using Unity.Entities;
using Unity.Collections;

namespace Athomield.AStar
{
    public static class PathfindingUtility 
    {
        public static float2 V2FromV3(float3 _vector3)
        {
            return new float2(_vector3.x, _vector3.z);
        }
    }
}
