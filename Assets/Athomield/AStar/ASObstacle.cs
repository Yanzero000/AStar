using Unity.Entities;
using Unity.Mathematics;

namespace Athomield.AStar
{
    public struct ASObstacle : IComponentData //Obstacle, must be attached on a collider with set layer mask
    {
        public int PenaltyOnObstacleValue; //An obstacle can have a penalty to make walking near it's edges less appealing for agents
    }
}