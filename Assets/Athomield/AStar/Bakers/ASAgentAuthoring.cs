using UnityEngine;
using Unity.Entities;
using Unity.Mathematics;

namespace Athomield.AStar
{
    public class ASAgentAuthoring : MonoBehaviour
    {
        public float MaxSpeed;
        public float Radius;
        public float Height;

        [Tooltip("Rotation speed of the agent")]
        public float TurnSpeed;

        [Tooltip("Suffecient distance from target to stop")]
        public float StoppingDistance;

        [Tooltip("Min distance for next target point to count as reached. Setting this to a negative value will keep it at Grid.NodeSize")]
        public float NextTargetTouchDistance;

        [Tooltip("Activate avoidance for this agent. If deactivated, will not avoid and will not be avoided")]
        public bool ActivateAvoidance;

        [Tooltip("Other agents will not avoid this when it's desination has been reached")]
        public bool IgnoreAvoidanceWhenDestReached;

        public bool HasIntitalDestination;

        public Vector3 InitialDestination;

        public class ASAgentBaker : Baker<ASAgentAuthoring>
        {
            public override void Bake(ASAgentAuthoring authoring)
            {
                var entity = GetEntity(TransformUsageFlags.Dynamic);
                ASAgent agent = new ASAgent()
                {
                    MaxSpeed = authoring.MaxSpeed,
                    Radius = authoring.Radius,
                    Height = authoring.Height,

                    TurnSpeed = authoring.TurnSpeed,
                    NextTargetTouchDistance = authoring.NextTargetTouchDistance,

                    IgnoreAvoidanceWhenDestReached = authoring.IgnoreAvoidanceWhenDestReached,
                    StoppingDistance = authoring.StoppingDistance
                };

                ASPathFollower follower = new ASPathFollower()
                {
                    PathAvailable = false,
                    TargetIndex = 0
                };

                ASPathfindingRequester requester = new ASPathfindingRequester()
                {
                    Destination = new float3(authoring.InitialDestination.x, authoring.InitialDestination.y, authoring.InitialDestination.z),
                    RequestEntity = Entity.Null,
                    RequestGiven = !authoring.HasIntitalDestination,
                };

                ASAvoidanceAgent avoidance = new ASAvoidanceAgent()
                {
                    TimeHorizon = 2
                };

                AddComponent(entity, agent);
                AddComponent(entity, follower);
                AddComponent(entity, requester);
                AddBuffer<ASPathBufferComponent>(entity);

                if (authoring.ActivateAvoidance)
                {
                    AddComponent(entity, avoidance);
                    AddBuffer<ASAgentNeighboursBufferComponent>(entity);
                }
            }
        }
    }
}