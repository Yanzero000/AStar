using Unity.Entities;

namespace Athomield.AStar
{
    public struct ASPenalty : IComponentData //Path penalty, must be attached on a collider with set layer mask
    {
        public int PenaltyValue; //A penalty makes walking on the nodes less appealing, useful for creating paths etc...
    }
}