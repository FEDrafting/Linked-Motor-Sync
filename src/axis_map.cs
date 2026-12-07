using System;

namespace LinkedMotorSync
{
    internal static class AxisMap
    {
        internal static int active_index(int[] active_joints, int raw_index)
        {
            Invariant.require(active_joints != null, "Active mask supplied.");
            Invariant.require(active_joints.Length <= Limits.joints_max, "Active mask bounded.");
            for (int index = 0; index < active_joints.Length; index++)
            {
                if (active_joints[index] - 1 == raw_index) return index;
            }
            return -1;
        }

        internal static int named_joint_index(string[] names, int count, string name)
        {
            Invariant.require(count >= 0, "Name count nonnegative.");
            Invariant.require(count <= Limits.config_joints_max, "Name count bounded.");
            Invariant.require(names.Length >= count, "Names buffer covers count.");
            Invariant.require(name != null, "Joint name supplied.");
            for (int index = 0; index < count; index++)
            {
                if (string.Equals(names[index], name, StringComparison.Ordinal)) return index;
            }
            return -1;
        }
    }
}
