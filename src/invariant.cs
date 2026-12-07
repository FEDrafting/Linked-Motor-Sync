using System;

namespace LinkedMotorSync
{
    internal static class Invariant
    {
        // Programmer errors must remain fatal in Release and bypass operational error handlers.
        internal static void require(bool condition, string message)
        {
            if (condition) return;
            Environment.FailFast("Linked Motor Sync invariant: " + message);
        }
    }

    internal static class Limits
    {
        internal const int controllers_max = 8;
        internal const int bindings_max = 32;
        internal const int links_max = 32;
        internal const int joints_max = 12;
        internal const int config_joints_max = 128;
        internal const int units_max = 128;
        internal const int timer_interval_ms = 50;
        internal const int interaction_settle_ms = 150;
        internal const int refresh_interval_ms = 2000;
        internal const int verify_timeout_ms = 1500;
        internal const int operation_timeout_ms = 5000;
        internal const double tolerance_linear_m = 0.00001;
        internal const double tolerance_angular_rad = 0.00001;

        internal static void validate()
        {
            Invariant.require(joints_max <= config_joints_max, "Joint capacity ordering.");
            Invariant.require(bindings_max >= controllers_max, "Controller binding capacity.");
            Invariant.require(timer_interval_ms > 0, "Timer advances housekeeping.");
            Invariant.require(timer_interval_ms < verify_timeout_ms, "Timer before timeout.");
            Invariant.require(interaction_settle_ms < verify_timeout_ms, "Settle before timeout.");
            Invariant.require(verify_timeout_ms < operation_timeout_ms, "Timeout ordering.");
        }
    }
}
