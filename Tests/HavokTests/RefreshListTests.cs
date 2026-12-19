using System.Collections.Generic;
using System.Linq;
using RealWheelPhysics;
using Xunit;

namespace RealWheelPhysicsTests
{
    // The list of wheels the plugin brings to the chosen mode a few at a time (WheelMode).
    public class RefreshListTests
    {
        private static List<string> TakeAll(RefreshList<string> list)
        {
            var taken = new List<string>();
            list.TakeWaiting(int.MaxValue, taken);
            return taken;
        }

        [Fact]
        public void TakesOnlyWaitingItems()
        {
            var list = new RefreshList<string>();
            list.Add("done1", isDone: true);
            list.Add("wait1", isDone: false);
            list.Add("done2", isDone: true);
            list.Add("wait2", isDone: false);
            Assert.Equal(new[] { "wait1", "wait2" }, TakeAll(list).OrderBy(x => x));
            Assert.Empty(TakeAll(list));
            Assert.Equal(4, list.Count);
        }

        [Fact]
        public void TakesAtMostTheGivenNumber()
        {
            var list = new RefreshList<string>();
            for (int i = 0; i < 5; i++)
                list.Add("w" + i, isDone: false);
            var taken = new List<string>();
            list.TakeWaiting(2, taken);
            Assert.Equal(2, taken.Count);
            Assert.Equal(3, list.Waiting);
            list.TakeWaiting(10, taken);
            Assert.Equal(5, taken.Distinct().Count());
        }

        [Fact]
        public void AddingTwiceKeepsOneEntry()
        {
            var list = new RefreshList<string>();
            Assert.True(list.Add("a", isDone: false));
            Assert.False(list.Add("a", isDone: true));
            Assert.Equal(1, list.Count);
            Assert.Equal(new[] { "a" }, TakeAll(list));
        }

        [Fact]
        public void RemovingADoneItemLeavesTheWaitingOnes()
        {
            var list = new RefreshList<string>();
            list.Add("done1", isDone: true);
            list.Add("done2", isDone: true);
            list.Add("wait1", isDone: false);
            list.Add("wait2", isDone: false);
            Assert.True(list.Remove("done1"));
            Assert.Equal(3, list.Count);
            Assert.Equal(new[] { "wait1", "wait2" }, TakeAll(list).OrderBy(x => x));
        }

        [Fact]
        public void RemovingAWaitingItemDropsIt()
        {
            var list = new RefreshList<string>();
            list.Add("done1", isDone: true);
            list.Add("wait1", isDone: false);
            list.Add("wait2", isDone: false);
            Assert.True(list.Remove("wait1"));
            Assert.False(list.Remove("wait1"));
            Assert.Equal(new[] { "wait2" }, TakeAll(list));
            Assert.False(list.Contains("wait1"));
        }

        [Fact]
        public void MarkingAllWaitingTakesEverything()
        {
            var list = new RefreshList<string>();
            list.Add("a", isDone: true);
            list.Add("b", isDone: false);
            TakeAll(list);
            list.MarkAllWaiting();
            Assert.Equal(new[] { "a", "b" }, TakeAll(list).OrderBy(x => x));
        }

        [Fact]
        public void MarkingOneDoneSkipsIt()
        {
            var list = new RefreshList<string>();
            list.Add("a", isDone: false);
            list.Add("b", isDone: false);
            list.Add("c", isDone: false);
            Assert.True(list.MarkDone("b"));
            Assert.False(list.MarkDone("b"));
            Assert.Equal(new[] { "a", "c" }, TakeAll(list).OrderBy(x => x));
            Assert.True(list.Remove("b"));
            Assert.Equal(2, list.Count);
            Assert.Equal(0, list.Waiting);
        }

        [Fact]
        public void MarkingOneWaitingTakesItAgain()
        {
            var list = new RefreshList<string>();
            list.Add("a", isDone: true);
            list.Add("b", isDone: true);
            list.Add("c", isDone: false);
            Assert.True(list.MarkWaiting("a"));
            Assert.False(list.MarkWaiting("a"));
            Assert.False(list.MarkWaiting("x"));
            Assert.Equal(new[] { "a", "c" }, TakeAll(list).OrderBy(x => x));
            Assert.True(list.Remove("b"));
            Assert.Equal(2, list.Count);
            Assert.Equal(0, list.Waiting);
        }
    }
}
