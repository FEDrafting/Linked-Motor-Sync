namespace LinkedMotorSync
{
    internal sealed class InteractionGate
    {
        private long not_before_ms;
        internal uint version;

        internal void observe_joint(long now_ms)
        {
            Invariant.require(now_ms >= 0, "Monotonic input timestamp nonnegative.");
            Invariant.require(now_ms < long.MaxValue - Limits.interaction_settle_ms,
                "Settle deadline fits timestamp width.");
            not_before_ms = now_ms + Limits.interaction_settle_ms;
        }

        internal void observe_mouse(long now_ms)
        {
            Invariant.require(now_ms >= 0, "Monotonic mouse timestamp nonnegative.");
            Invariant.require(Limits.interaction_settle_ms > 0, "Positive release settling time.");
            // Equality is only compared across a bounded operation, far shorter than a wrap.
            version = unchecked(version + 1);
            observe_joint(now_ms);
        }

        internal bool can_commit(long now_ms, bool mouse_buttons_held)
        {
            Invariant.require(now_ms >= 0, "Monotonic scheduler timestamp nonnegative.");
            Invariant.require(not_before_ms >= 0, "Input deadline nonnegative.");
            if (mouse_buttons_held)
            {
                observe_mouse(now_ms);
                return false;
            }
            return now_ms >= not_before_ms;
        }
    }
}
