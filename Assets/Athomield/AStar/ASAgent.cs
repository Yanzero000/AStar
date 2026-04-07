using Unity.Entities;
using Unity.Mathematics;

namespace Athomield.AStar
{
    public struct ASAgent : IComponentData //Basic Agent
    {
        public float MaxSpeed;  //Speed of agent when moving
        public float Radius; //Radius of Agent
        public float Height; //Height of Agent
        public float TurnSpeed; //Turn speed when moving

        public float NextTargetTouchDistance; //When moving from point to point in the path, this is the min distance that the agent will find enough to consider point reached (best value tends to be Grid.NodeSize but can vary, setting this value to a negative value will automatically use Grid.NodeSize)

        public bool IgnoreAvoidanceWhenDestReached; //Stop being condidered as an avoidance agent if destination is reached, even if ASAvoidanceAgent is still attached.

        public float StoppingDistance; //Distance from target point to consider it reached 
        public float3 CurrentVelocity; //Current Agent Velocity
    }

    public struct ASPathFollower : IComponentData //Path following data
    {
        public bool PathAvailable; //Is path available ?
        public int TargetIndex; //Point index in ASPathBufferComponent that is being persued
        public bool DestinationReached; //Is destination reached ?
    }

    public struct ASPathfindingRequester : IComponentData //Requests paths from the pathfindind system
    {
        public float3 Destination; //Destination point
        public bool RequestGiven; //Is path given to the requester system ? Set this to false to request new path
        public Entity RequestEntity; //Request entity being managed by the pathfindider (don't set this, it will be set by the requester system)
    }

    public struct ASConstantTargetFollower : IComponentData //Attach this for contant following of a target entity
    {
        public Entity Target; //Target entity to be followed (!!! Has to have a LocalTransform)
        public bool RecalculateOnStationary; //Recalucate even if target does not move (Not recommended to set this to true, unless environment is changing constantly)
        public float3 TargetLastPosition; //This position keeps track to know whether or not the target moved
    }

    public struct ASAvoidanceAgent : IComponentData //Avoidance agent, attach this to agent or it will be ignored by avoidance
    {
        public float TimeHorizon; //How far in the future to predict collision (standard value is 2)
    }

    [InternalBufferCapacity(0)] //Store all agents in heap
    public struct ASAgentNeighboursBufferComponent : IBufferElementData //The neighbours that will be taken into account by avoidance, must be attached to agent along an ASAvoidanceAgent, but not set as it will be set automatically
    {
        public Entity Agent; //Neighbour Agent
    }

    public struct ASTestSphere : IComponentData
    {

    }
}