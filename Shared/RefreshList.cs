using System.Collections.Generic;

namespace RealWheelPhysics
{
    // Items that are either done (in the current mode) or waiting to be brought to it, a few at a time. The list holds
    // the done ones in [0, done) and the waiting ones in [done, Count); adding, removing and marking are O(1) swaps, so
    // switching the mode never walks the whole list in one go. Not thread-safe: the caller locks.
    internal sealed class RefreshList<T>
    {
        private readonly List<T> items = new List<T>();
        private readonly Dictionary<T, int> index = new Dictionary<T, int>();
        private int done;

        internal int Count => items.Count;
        internal int Waiting => items.Count - done;
        internal bool Contains(T item) => index.ContainsKey(item);

        // false when the item is listed already
        internal bool Add(T item, bool isDone)
        {
            if (index.ContainsKey(item))
                return false;
            items.Add(item);
            index[item] = items.Count - 1;
            if (isDone)
            {
                Swap(items.Count - 1, done);
                done++;
            }
            return true;
        }

        internal bool Remove(T item)
        {
            if (!index.TryGetValue(item, out int i))
                return false;
            if (i < done)
            {
                // to the last done place, which then joins the waiting ones
                Swap(i, done - 1);
                done--;
                i = done;
            }
            int last = items.Count - 1;
            Swap(i, last);
            items.RemoveAt(last);
            index.Remove(item);
            return true;
        }

        internal void MarkAllWaiting() => done = 0;

        // false when the item is not listed or done already
        internal bool MarkDone(T item)
        {
            if (!index.TryGetValue(item, out int i) || i < done)
                return false;
            Swap(i, done);
            done++;
            return true;
        }

        // false when the item is not listed or waiting already
        internal bool MarkWaiting(T item)
        {
            if (!index.TryGetValue(item, out int i) || i >= done)
                return false;
            Swap(i, done - 1);
            done--;
            return true;
        }

        // up to max waiting items, marked done
        internal void TakeWaiting(int max, List<T> output)
        {
            for (; max > 0 && done < items.Count; max--)
                output.Add(items[done++]);
        }

        private void Swap(int a, int b)
        {
            if (a == b)
                return;
            T x = items[a], y = items[b];
            items[a] = y;
            items[b] = x;
            index[y] = a;
            index[x] = b;
        }
    }
}
