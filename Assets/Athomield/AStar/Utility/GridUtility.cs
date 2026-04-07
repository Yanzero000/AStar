using Unity.Mathematics;
using Unity.Transforms;
using Unity.Collections;
using Unity.Entities;

namespace Athomield.AStar
{
    public static class GridUtility 
    {
        private static Entity mGridEntity;
        public static Entity GetGridEntity()
        {
            return mGridEntity;
        }

        public static void SetGridEntity(Entity _gridEntity)
        {
            mGridEntity = _gridEntity;
        }

        public static float3 GridCoordsToWorld(int _x, int _y, ASGrid _grid, LocalTransform _transform)
        {
            float3 startCorner = new float3(_transform.Position.x, _transform.Position.y, _transform.Position.z) - math.right() * ((_grid.NodeXCount * _grid.NodeSize) / 2) - math.forward() * ((_grid.NodeYCount * _grid.NodeSize) / 2);

            return startCorner + math.right() * ((_x * _grid.NodeSize * 2 + _grid.NodeSize) / 2) + math.forward() * ((_y * _grid.NodeSize * 2 + _grid.NodeSize) / 2);
        }

        public static float3 GridCoordsToWorldForAgent(int _x, int _y, ASGrid _grid, LocalTransform _transform, ASAgent _agent)
        {
            float3 startCorner = new float3(_transform.Position.x, _transform.Position.y, _transform.Position.z) - math.right() * ((_grid.NodeXCount * _grid.NodeSize) / 2) - math.forward() * ((_grid.NodeYCount * _grid.NodeSize) / 2);

            return startCorner + math.right() * ((_x * _grid.NodeSize * 2 + _grid.NodeSize) / 2) + math.forward() * ((_y * _grid.NodeSize * 2 + _grid.NodeSize) / 2) + math.up() * _agent.Height / 2;
        }

        public static ASNode WorldPosToNode(float3 _pos, ASGrid _grid, LocalTransform _gridLocalTransform, NativeArray<ASNode> _nodes)
        {
            float percentX = math.clamp((_pos.x - _gridLocalTransform.Position.x + (_grid.NodeXCount * _grid.NodeSize) / 2) / (_grid.NodeXCount * _grid.NodeSize), 0, 1);
            float percentY = math.clamp((_pos.z - _gridLocalTransform.Position.z + (_grid.NodeYCount * _grid.NodeSize) / 2) / (_grid.NodeYCount * _grid.NodeSize), 0, 1);

            int x = (int)math.round((_grid.NodeXCount - 1) * percentX);
            int y = (int)math.round((_grid.NodeYCount - 1) * percentY);

            int d = _grid.NodeXCount > _grid.NodeYCount ? _grid.NodeXCount : _grid.NodeYCount;

            int index = 0;
            if (_grid.NodeXCount > _grid.NodeYCount)
                index = x + y * d;
            else index = y + x * d;

            ASNode newNode = _nodes[index];

            return newNode;
        }
        
        public static ASNode WorldPosToNode(float3 _pos, ASGrid _grid, LocalTransform _gridLocalTransform, DynamicBuffer<ASGridNodesBufferComponent> _nodes)
        {
            float percentX = math.clamp((_pos.x - _gridLocalTransform.Position.x + (_grid.NodeXCount * _grid.NodeSize) / 2) / (_grid.NodeXCount * _grid.NodeSize), 0, 1);
            float percentY = math.clamp((_pos.z - _gridLocalTransform.Position.z + (_grid.NodeYCount * _grid.NodeSize) / 2) / (_grid.NodeYCount * _grid.NodeSize), 0, 1);

            int x = (int)math.round((_grid.NodeXCount - 1) * percentX);
            int y = (int)math.round((_grid.NodeYCount - 1) * percentY);

            int d = _grid.NodeXCount > _grid.NodeYCount ? _grid.NodeXCount : _grid.NodeYCount;

            int index = 0;
            if (_grid.NodeXCount > _grid.NodeYCount)
                index = x + y * d;
            else index = y + x * d;

            ASNode newNode = _nodes[index].Node;

            return newNode;
        }

        public static int NodeFCost(ASNode _node)
        {
            return _node.HCost + _node.GCost;
        }

        public static NativeArray<int2> NodePossibleNeighbours(Allocator _allocator)
        {
            NativeArray<int2> neighboursOffsetIndecies = new NativeArray<int2>(8, _allocator);

            neighboursOffsetIndecies[0] = new int2(1, 0);
            neighboursOffsetIndecies[4] = new int2(-1, 0);

            neighboursOffsetIndecies[2] = new int2(1, 1);
            neighboursOffsetIndecies[3] = new int2(-1, -1);

            neighboursOffsetIndecies[1] = new int2(0, 1);
            neighboursOffsetIndecies[5] = new int2(0, -1);

            neighboursOffsetIndecies[6] = new int2(-1, 1);
            neighboursOffsetIndecies[7] = new int2(1, -1);

            return neighboursOffsetIndecies;
        }

        public static int NodeDistance(ASNode _node1, ASNode _node2)
        {
            int xDis = math.abs(_node1.X - _node2.X);
            int yDis = math.abs(_node1.Y - _node2.Y);

            if (xDis > yDis)
                return 14 * yDis + 10 * (xDis - yDis);

            return 14 * xDis + 10 * (yDis - xDis);
        }

    }
}