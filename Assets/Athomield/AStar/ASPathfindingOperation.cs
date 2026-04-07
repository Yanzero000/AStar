using Unity.Entities;
using Unity.Collections;
using Unity.Mathematics;

namespace Athomield.AStar
{
    public struct ASPathfindingOperation : IComponentData //A pathfinding operation, created by path requester
    {
        public float3 StartPoint; //Starting point
        public float3 TargetPoint; //End point
    }

    [InternalBufferCapacity(0)] //Store points in heap
    public struct ASPathBufferComponent : IBufferElementData //Pathpoints for the agent to follow
    {
        public float3 Point; //Point for agent to go to
    }

    public struct ASPathfindingResult : IComponentData //Result from pathfinding operation
    {
        public bool PathFound; //Was path found ?
        public bool FinishedSearch; // Was operation complete ?
    }

    [InternalBufferCapacity(0)] //Store operations in heap
    public struct ASPathfindingOperationsBuffer : IBufferElementData //the queue buffer that stores the pathfinding operations 
    {
         public Entity RequestingAgentEntity; //Agent that is sending the request
         public ASPathfindingOperation Operation; //The operation
    }
}
