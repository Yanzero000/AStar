using UnityEngine;
using Unity.Entities;
using Unity.Mathematics;

namespace Athomield.AStar
{
    public class GridAuthoring : MonoBehaviour
    {
        [Header("Grid")]
        public Vector2 mGridSize;
        public float mNodeSize;
        
        [Tooltip("Number of max neighbors to consider when calculating for avoidance")]
        public int AvoidanceNeighbours;
        
        [Tooltip("Force all agents to recalculate their paths upon grid refresh")]
        public bool RecalcPathsAfterGridRefresh;

        [Tooltip("What to do when agent and target point are inaccessible to each other")]
        public DifferentIslandsPolicy DifferentIslandsPolicy;

        [Tooltip("if target is an inaccessible node, how far to to look for an accessible node in a radial direction (best between 10-20 increasing with grid density)")]
        public int TargetInaccessibleSearchTolerance;

        [Tooltip("Max number of pathfinding operations to calculate per frame")]
        public int MaxPathfindingOpsPerFrame;
        
        public LayerMask InaccessibleNodes;
        public LayerMask PenaltyNodes;

        public class GridBaker : Baker<GridAuthoring>
        {
            public override void Bake(GridAuthoring authoring)
            {
                var entity = GetEntity(TransformUsageFlags.Dynamic);
                
                GridUtility.SetGridEntity(entity);

                ASGrid grid = new ASGrid
                {
                    NodeXCount = (int)math.round(authoring.mGridSize.x / authoring.mNodeSize),
                    NodeYCount = (int)math.round(authoring.mGridSize.y / authoring.mNodeSize),
                    NodeSize = authoring.mNodeSize,
                    AvoidanceNeighbours = authoring.AvoidanceNeighbours,
                    RecalcPathsAfterGridRefresh = authoring.RecalcPathsAfterGridRefresh,
                    InaccessibleLMIndex = authoring.InaccessibleNodes.value,
                    PenaltyLMIndex = authoring.PenaltyNodes.value,
                    DifferentIslandsPolicy = authoring.DifferentIslandsPolicy,
                    TargetInaccessibleSearchTolerance = authoring.TargetInaccessibleSearchTolerance
                };

                ASPathfindingParameters pathfindingParameters = new ASPathfindingParameters()
                {
                    MaxPathfindingOpsPerFrame = authoring.MaxPathfindingOpsPerFrame
                };
                    
                AddComponent(entity,grid) ;
                AddComponent(entity,pathfindingParameters) ;
                AddBuffer<ASPathfindingOperationsBuffer>(entity) ;
                AddBuffer<ASNodeIslandIDBufferComponent>(entity);

                DynamicBuffer<ASGridNodesBufferComponent> nodes = AddBuffer<ASGridNodesBufferComponent>(entity);
                
                nodes.Length = grid.NodeXCount * grid.NodeYCount;

                int d = grid.NodeXCount > grid.NodeYCount ? grid.NodeXCount : grid.NodeYCount;

                for (int x = 0; x < grid.NodeXCount; x++)
                {
                    for (int y = 0; y < grid.NodeYCount; y++)
                    {
                        ASNode newNode = new ASNode()
                        {
                            X = x,
                            Y = y,
                            IsAccessible = true,
                        };
                        int index;
                        if (grid.NodeXCount > grid.NodeYCount)
                            index = x + y * d;
                        else index = y + x * d;

                        nodes[index] = new ASGridNodesBufferComponent() { Node = newNode };
                    }
                }

                /*var additionalA = CreateAdditionalEntity(TransformUsageFlags.Dynamic, entityName: "Additional A");
                var additionalB = CreateAdditionalEntity(TransformUsageFlags.Dynamic, entityName: "Additional B");

                AddComponent(additionalA, new Additional { SomeValue = 123 });
                AddComponent(additionalB, new Additional { SomeValue = 234 });*/
            }
        }
    }
}
