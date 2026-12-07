namespace LinkedMotorSync
{
    internal enum TracePhase
    {
        StationExternal,
        StationOwnPreview,
        CommitRequested,
        CommitCompleted,
        StationRepairRequested,
        StationLivePreviewRequested,
        ControllerReadback
    }

    internal struct PositionSample
    {
        internal long time_ms;
        internal TracePhase phase;
        internal string master_name;
        internal string follower_name;
        internal double master_si;
        internal double follower_si;
        internal bool prismatic;
        internal int operation;
    }

    internal sealed class PositionTrace
    {
        internal const int capacity = 256;
        private readonly PositionSample[] samples = new PositionSample[capacity];
        private int next;
        internal int count;
        internal uint version;

        internal void record(ref PositionSample sample)
        {
            Invariant.require(sample.time_ms >= 0, "Trace timestamp nonnegative.");
            Invariant.require(sample.master_name != null, "Trace master identity supplied.");
            Invariant.require(sample.follower_name != null, "Trace follower identity supplied.");
            Invariant.require(next < capacity, "Trace ring index bounded.");
            samples[next] = sample;
            next = (next + 1) % capacity;
            count = System.Math.Min(count + 1, capacity);
            version = unchecked(version + 1);
        }

        internal void read(int index, out PositionSample sample)
        {
            Invariant.require(index >= 0, "Trace read index nonnegative.");
            Invariant.require(index < count, "Trace read index within retained samples.");
            int position = (next - count + index + capacity) % capacity;
            sample = samples[position];
        }
    }
}
