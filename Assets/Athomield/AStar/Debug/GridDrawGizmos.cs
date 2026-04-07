using System;
using Unity.Entities;
using Unity.Mathematics;
using Unity.Transforms;
using UnityEngine;

namespace Athomield.AStar
{
    public class GridDrawGizmos : MonoBehaviour
    {
        private EntityManager mEntityManager;

        [SerializeField]
        Color GridColor;

        [SerializeField]
        Color GridWireColor;

        [SerializeField]
        bool ShowGrid;

        [SerializeField]
        bool ShowGridIslands;
        [SerializeField]
        Color[] IslandColors;
        
        [SerializeField]
        bool ShowPenalties;

        [SerializeField] private int MaxPenalty;

        [SerializeField]
        bool ShowPaths;
        
        private void OnDrawGizmos()
        {
            if (mEntityManager == default)
                mEntityManager = World.DefaultGameObjectInjectionWorld.EntityManager;

            if (MaxPenalty <= 0) MaxPenalty = 0;
            
            var agentsQuery = mEntityManager.CreateEntityQuery(new []{ComponentType.ReadOnly<ASPathBufferComponent>(), ComponentType.ReadOnly<LocalTransform>()});
            var agentEntities = agentsQuery.ToEntityArray(Unity.Collections.Allocator.Temp);
            
            if(ShowGrid)
            {
                var query = mEntityManager.CreateEntityQuery(ComponentType.ReadOnly<ASGrid>());
                //var transforms = query.ToComponentDataArray<DynamicBuffer<ASGridNodesBufferComponent>>(Unity.Collections.Allocator.Temp);
                var entities = query.ToEntityArray(Unity.Collections.Allocator.Temp);

                foreach (var entity in entities)
                {
                    ASGrid grid = mEntityManager.GetComponentData<ASGrid>(entity);
                    LocalTransform transform = mEntityManager.GetComponentData<LocalTransform>(entity);
                    DynamicBuffer<ASGridNodesBufferComponent> nodes = mEntityManager.GetBuffer<ASGridNodesBufferComponent>(entity);
                    DynamicBuffer<ASNodeIslandIDBufferComponent> nodeIslands = mEntityManager.GetBuffer<ASNodeIslandIDBufferComponent>(entity);

                    Vector3 startCorner = new Vector3(transform.Position.x, transform.Position.y, transform.Position.z) - Vector3.right * ((grid.NodeXCount * grid.NodeSize) / 2) - Vector3.forward * ((grid.NodeYCount * grid.NodeSize) / 2);
                    int d = grid.NodeXCount > grid.NodeYCount ? grid.NodeXCount : grid.NodeYCount;

                    for (int x = 0; x < grid.NodeXCount; x++)
                    {
                        for (int y = 0; y < grid.NodeYCount; y++)
                        {
                            int index = 0;
                            if (grid.NodeXCount > grid.NodeYCount)
                                index = x + y * d;
                            else index = y + x * d;

                            Gizmos.color = nodes[index].Node.IsAccessible ? GridColor : Color.red;

                            if(ShowGridIslands && Application.isPlaying && nodeIslands.Length > 0 && nodes[index].Node.IsAccessible)
                            {
                                if(IslandColors.Length - 1 < nodeIslands[index].IslandID)
                                {
                                    GenerateRandomColors(nodeIslands[index].IslandID + 1);
                                }

                                Gizmos.color = IslandColors[nodeIslands[index].IslandID];
                            }

                            if(ShowPenalties && Application.isPlaying)
                            {
                                float penC = nodes[index].Node.Penalty / (float)MaxPenalty;
                                Gizmos.color = new Color(penC, penC, penC);
                            }

                                //Gizmos.color = nodes[index].Node.Explored ? Color.blue : Gizmos.color;

                            Gizmos.DrawCube(startCorner + Vector3.right * ((x * grid.NodeSize * 2 + grid.NodeSize) / 2) + Vector3.forward * ((y * grid.NodeSize * 2 + grid.NodeSize)/2), new Vector3(grid.NodeSize, 0.1f, grid.NodeSize));

                            Gizmos.color = GridWireColor;
                            Gizmos.DrawWireCube(startCorner + Vector3.right * ((x * grid.NodeSize * 2 + grid.NodeSize) / 2) + Vector3.forward * ((y * grid.NodeSize * 2 + grid.NodeSize) / 2), new Vector3(grid.NodeSize, 0.1f, grid.NodeSize));
                        }
                    }
                    //Gizmos.DrawSphere(transform.Position, 0.5f);
                }

                entities.Dispose();
            }
            //if(!Application.isPlaying) return;
            
            foreach (var agentEntity in agentEntities)
            {
                if(ShowPaths)
                {
                    DynamicBuffer<ASPathBufferComponent> pathPoints = mEntityManager.GetBuffer<ASPathBufferComponent>(agentEntity);
                    for (int i = 0; i < pathPoints.Length - 1; i++)
                    {
                        Gizmos.color = Color.yellow;
                        Gizmos.DrawLine(pathPoints[i].Point, pathPoints[i + 1].Point);
                    }
                }

                ASAgent agent = mEntityManager.GetComponentData<ASAgent>(agentEntity);
                LocalTransform agentLocTr = mEntityManager.GetComponentData<LocalTransform>(agentEntity);

                DrawAgentCyl(agent.Radius, agent.Height, agentLocTr.Position, agentLocTr.Rotation) ;
            }

            agentEntities.Dispose();
        }

        void DrawAgentCyl(float _radius, float _height, float3 _pos, quaternion _rot)
        {
            Gizmos.color = Color.red * .7f + Color.yellow * .7f;
            int segments = 20;

            Vector3 center = _pos;
            Quaternion rotation = _rot;
            Vector3 up = rotation * Vector3.up;

            Vector3 topCenter = center + up * _height / 2;
            Vector3 bottomCenter = center - up * _height / 2;

            DrawCircle(topCenter, _radius, rotation, segments);
            DrawCircle(bottomCenter, _radius, rotation, segments);

            // Draw vertical lines connecting the circles
            int lineSegments = 4;

            for (int i = 0; i < lineSegments; i++)
            {
                float angle = i * Mathf.PI * 2 / lineSegments;
                Vector3 dir = rotation * new Vector3(Mathf.Cos(angle), 0, Mathf.Sin(angle));
                Vector3 topPoint = topCenter + dir * _radius;
                Vector3 bottomPoint = bottomCenter + dir * _radius;
                Gizmos.DrawLine(topPoint, bottomPoint);
            }
        }

        void DrawCircle(Vector3 center, float radius, Quaternion rotation, int segments)
        {
            Vector3 right = rotation * Vector3.right;
            Vector3 forward = rotation * Vector3.forward;
            Vector3 prevPoint = center + right * radius;

            for (int i = 1; i <= segments; i++)
            {
                float angle = i * Mathf.PI * 2 / segments;
                Vector3 dir = right * Mathf.Cos(angle) + forward * Mathf.Sin(angle);
                Vector3 nextPoint = center + dir * radius;
                Gizmos.DrawLine(prevPoint, nextPoint);
                prevPoint = nextPoint;
            }
        }
    
        void GenerateRandomColors(int _newLength)
        {
            IslandColors = new Color[_newLength];

            for (int i = 0; i < _newLength; i++)
            {
                IslandColors[i] =  new Color(UnityEngine.Random.Range(0, 1f), UnityEngine.Random.Range(0, 1f), UnityEngine.Random.Range(0, 1f));
            }
        }
        
        
        private void Update()
        {
            if (mEntityManager == default)
                mEntityManager = World.DefaultGameObjectInjectionWorld.EntityManager;

            if (Input.GetKeyDown(KeyCode.A)) //Testing for refresh
            {
                var query = mEntityManager.CreateEntityQuery(ComponentType.ReadOnly<ASGrid>());
                //var transforms = query.ToComponentDataArray<DynamicBuffer<ASGridNodesBufferComponent>>(Unity.Collections.Allocator.Temp);
                var entities = query.ToEntityArray(Unity.Collections.Allocator.Temp);

                foreach (var entity in entities)
                {
                    ASGrid grid = mEntityManager.GetComponentData<ASGrid>(entity);
                    grid.RefreshGrid = true;
                    mEntityManager.SetComponentData(entity, grid);
                    Debug.LogError("Regiter");
                }
            }
        }
    }
}