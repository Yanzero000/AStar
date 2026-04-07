using System;
using Unity.Collections;
using UnityEngine;


namespace Athomield.AStar
{
    public struct NativeMinHeap<T> : IDisposable where T : unmanaged, IHeapItem<T>, IEquatable<T>
    {
        NativeArray<T> mItems;
        int mItemCount;

        public int Length => mItemCount;

        public NativeArray<T> Items { get => mItems; }

        public NativeMinHeap(int _maxHeapSize, Allocator _allocator)
        {
            mItems = new NativeArray<T>(_maxHeapSize, _allocator);
            mItemCount = 0;
        }

        public void SetItemAt(T _item, int _index)
        {
            mItems[_index] = _item;
        }

        public void Add(T _item)
        {
            _item.HeapIndex = mItemCount;
            mItems[mItemCount] = _item;

            BubbleUp(_item.HeapIndex);

            mItemCount++;
        }

        public void UpdateItem(T _item)
        {
            BubbleUp(_item.HeapIndex);
            BubbleDown(_item.HeapIndex);
        }

        private void BubbleUp(int _itemIndex)
        {
            while (_itemIndex > 0)
            {
                T item = mItems[_itemIndex];
                int parentIndex = (_itemIndex - 1) / 2;

                T parentItem = mItems[parentIndex];

                if (item.CompareTo(parentItem) > 0)
                {
                    SwapItems(item, parentItem);
                    _itemIndex = parentIndex;
                }
                else break;
            }
        }

        public bool Contains(T _item)
        {
            //Debug.LogError(_item.ToString() + " -- " + mItems[_item.HeapIndex].ToString() + " == " + mItems[_item.HeapIndex].Equals(_item));
            
            return mItems[_item.HeapIndex].Equals(_item);
        }

        private void BubbleDown(int _itemIndex)
        {
            while (true)
            {
                int childIndexLeft = _itemIndex * 2 + 1;
                int childIndexRight = _itemIndex * 2 + 2;
                int swapIndex = _itemIndex;
                
                if (childIndexLeft < mItemCount && 
                    mItems[childIndexLeft].CompareTo(mItems[swapIndex]) > 0)
                {
                    swapIndex = childIndexLeft;
                }

                if (childIndexRight < mItemCount && 
                    mItems[childIndexRight].CompareTo(mItems[swapIndex]) > 0)
                {
                    swapIndex = childIndexRight;
                }
                
                if (swapIndex == _itemIndex)
                {
                    break;
                }
                
                SwapItems(mItems[_itemIndex], mItems[swapIndex]);
                _itemIndex = swapIndex; 
            }
        }

        private void SwapItems(T _item1, T _item2)
        {
            //mItems[_item2.HeapIndex] = _item1; 
            //mItems[_item1.HeapIndex] = _item2;

            T newItem1 = mItems[_item1.HeapIndex];
            T newItem2 = mItems[_item2.HeapIndex];
            
            int itemTHeapIndex = newItem1.HeapIndex;
            newItem1.HeapIndex = newItem2.HeapIndex;
            newItem2.HeapIndex = itemTHeapIndex;

            mItems[newItem1.HeapIndex] = newItem1;
            mItems[newItem2.HeapIndex] = newItem2;
        }

        public T PopFirstItem()
        {
            T firstItem = mItems[0];
            mItemCount--;
            
            //mItems[0] = mItems[mItemCount];
            T item = mItems[mItemCount];
            item.HeapIndex = 0;
            mItems[0] = item;

            BubbleDown(0);
            return firstItem;
        }

        public string ToString(string _par)
        {
            string s = _par;
            for (int i = 0; i < mItemCount; i++)
            {
                s += mItems[i].ToString() + " | ";
            }

            return s;
        }

        public void Dispose()
        {
            mItems.Dispose();
        }
    }

    public interface IHeapItem<T> : IComparable<T>
    {
        int HeapIndex { get; set; }
    }
}