using System;

namespace ArmTrajectory
{
    /// <summary>定长环形缓冲：串口线程写，界面线程读，加锁开销极小。</summary>
    public sealed class SampleRing
    {
        private readonly JointSample[] _items;
        private readonly object _gate = new object();
        private int _head;
        private int _count;

        public SampleRing(int capacity)
        {
            _items = new JointSample[capacity];
        }

        public int Capacity
        {
            get { return _items.Length; }
        }

        public void Add(JointSample sample)
        {
            lock (_gate)
            {
                _items[_head] = sample;
                _head = (_head + 1) % _items.Length;
                if (_count < _items.Length) _count++;
            }
        }

        public int Snapshot(JointSample[] destination)
        {
            lock (_gate)
            {
                int count = Math.Min(_count, destination.Length);
                int start = (_head - _count + _items.Length * 2) % _items.Length;
                for (int i = 0; i < count; i++)
                {
                    destination[i] = _items[(start + i) % _items.Length];
                }
                return count;
            }
        }

        public void Clear()
        {
            lock (_gate)
            {
                _head = 0;
                _count = 0;
                Array.Clear(_items, 0, _items.Length);
            }
        }
    }
}
