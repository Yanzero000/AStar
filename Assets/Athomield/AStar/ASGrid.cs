using Unity.Entities;
using Unity.Collections;
using Unity.Mathematics;
using System;
using UnityEngine;

namespace Athomield.AStar
{
    public enum DifferentIslandsPolicy
    {
        DontPath,
        GoToClosest
    }
    public struct ASGrid : IComponentData //Grid
    {
        public float Width, Height; //Total width and height of grid
        public int NodeXCount, NodeYCount; //Width/NodeSize and Height/NodeSize
        public int InaccessibleLMIndex; //LayerMask value of Inaccessible nodes
        public int PenaltyLMIndex; //LayerMask value of Penalty nodes
        public float NodeSize; //Size of grid node
        public DifferentIslandsPolicy DifferentIslandsPolicy; //The grid will be seperated into islands, each island being an area closed off by inaccessible nodes
                                                                //What to do when an agent requests a path on different islands 
                                                                //Don't Path : Does not compute the path at all
                                                                //Go to closest : Goes to the closest no on the agents island (WARNING: this is not recommended
                                                                //if you have many agents and a dense grid )
        public int TargetInaccessibleSearchTolerance; //if target is an inaccessible node, how far to to look for an accessible node in a radial direction (best between 10-20 increasing with grid density)
        public int AvoidanceNeighbours; //Max Number of avoidance neighbour agents per agent, (best between 4 and 10)
        public bool RecalcPathsAfterGridRefresh; //Reclculate paths for agents after grid refresh ?
        public bool RefreshGrid; //Set it to true after adding or moving a new obstacle/penalty to reset nodes
        public bool RefreshIslands; //Automatically set to true (after grid refresh) to refresh islands
    }

    public struct ASPathfindingParameters : IComponentData //Additional PathfindingParameters
    {
        public int MaxPathfindingOpsPerFrame; //Max number of pathfinding operations to calculate per frame
    }

    [InternalBufferCapacity(0)]
    public struct ASGridNodesBufferComponent : IBufferElementData   //2D flattened array of nodes
    {
        public ASNode Node; //Node in grid
    }

    public struct ASNode : IEquatable<ASNode>, IHeapItem<ASNode> //Node
    {
        public bool IsAccessible; //Is node accessible/walkable ?
        public int X, Y; //X and Y coords of Node

        public int GCost; //G cost for A* algo
        public int HCost; //H cost for A* algo

        public int Penalty; //Penalty on node, makes it less appealing to walk on

        public int HeapIndex; //Min heap index
        
        public int PreviousNodeIndex; //Used to retrace path when pathfinding system finds target point

        //public bool Explored;
        
        int IHeapItem<ASNode>.HeapIndex { get => HeapIndex; set => HeapIndex = value; }

        public int CompareTo(ASNode _other)
        {
            int compare = GridUtility.NodeFCost(this).CompareTo(GridUtility.NodeFCost(_other));
            if (compare == 0)
            {
                compare = HCost.CompareTo(_other.HCost);
            }

            return -compare;
        }

        public bool Equals(ASNode other)
        {
            return X == other.X &&
                   Y == other.Y;
        }

        public override string ToString()
        {
            //return "(" + X.ToString() + "," + Y.ToString() + ")" ;
            return (GCost + HCost).ToString();
        }

        public override int GetHashCode()
        {
            return X ^ (Y << 16) ^ (Y >> 16);
            //return X.GetHashCode() ^ Y.GetHashCode();
        }
    }

    [InternalBufferCapacity(0)]
    public struct ASNodeIslandIDBufferComponent : IBufferElementData  //2D flattened array of nodes, contains the ids of each node
    {
        public int IslandID;
    }
}