using System.Threading;

namespace LinkedMotorSync
{
    internal sealed class WorkSignal
    {
        private int pending;
        internal bool emitting;

        internal void signal()
        {
            if (emitting) return;
            int previous = Interlocked.Exchange(ref pending, 1);
            Invariant.require(previous >= 0, "Previous pending work nonnegative.");
            Invariant.require(previous <= 1, "Previous work coalesced to one item.");
        }

        internal bool take()
        {
            Invariant.require(!emitting, "No consume during own event emission.");
            int value = Interlocked.Exchange(ref pending, 0);
            Invariant.require(value >= 0, "Pending work nonnegative.");
            Invariant.require(value <= 1, "Single coalesced work item.");
            return value == 1;
        }

        internal void reset()
        {
            Invariant.require(!emitting, "Reset outside SDK event emission.");
            int previous = Interlocked.Exchange(ref pending, 0);
            Invariant.require(previous >= 0, "Discarded pending work nonnegative.");
            Invariant.require(previous <= 1, "Discarded work coalesced to one item.");
        }
    }
}
