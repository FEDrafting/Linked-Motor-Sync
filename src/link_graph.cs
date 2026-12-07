using System;

namespace LinkedMotorSync
{
    internal struct Link
    {
        internal int master_index;
        internal int follower_index;
    }

    internal sealed class LinkGraph
    {
        internal readonly Link[] links = new Link[Limits.links_max];
        internal readonly int[] order = new int[Limits.links_max];
        private readonly bool[] visited = new bool[Limits.links_max];
        internal int count;
        internal bool sealed_graph;

        internal void reset()
        {
            Invariant.require(links.Length == Limits.links_max, "Fixed link capacity.");
            Invariant.require(order.Length == Limits.links_max, "Fixed order capacity.");
            count = 0;
            sealed_graph = false;
            Array.Clear(visited, 0, visited.Length);
        }

        internal void add(int master_index, int follower_index)
        {
            Invariant.require(!sealed_graph, "Graph mutable during discovery only.");
            Invariant.require(count < Limits.links_max, "Link space available.");
            Invariant.require(master_index >= 0, "Master index nonnegative.");
            Invariant.require(follower_index >= 0, "Follower index nonnegative.");
            links[count].master_index = master_index;
            links[count].follower_index = follower_index;
            count++;
        }

        internal bool seal(int joint_count)
        {
            Invariant.require(!sealed_graph, "Graph not sealed twice.");
            Invariant.require(joint_count <= Limits.joints_max, "Joint capacity respected.");
            if (count == 0) return false;
            for (int index = 0; index < count; index++)
            {
                Link link = links[index];
                if (link.master_index >= joint_count) return false;
                if (link.follower_index >= joint_count) return false;
                if (link.master_index == link.follower_index) return false;
                for (int other = 0; other < index; other++)
                {
                    if (links[other].follower_index == link.follower_index) return false;
                }
            }
            int ordered_count = 0;
            for (int pass = 0; pass < count; pass++)
            {
                for (int index = 0; index < count; index++)
                {
                    if (visited[index]) continue;
                    if (producer_pending(index)) continue;
                    order[ordered_count++] = index;
                    visited[index] = true;
                }
            }
            sealed_graph = ordered_count == count;
            Invariant.require(ordered_count <= count, "Each link emitted at most once.");
            return sealed_graph;
        }

        private bool producer_pending(int link_index)
        {
            Invariant.require(link_index >= 0, "Link index nonnegative.");
            Invariant.require(link_index < count, "Link index in range.");
            for (int index = 0; index < count; index++)
            {
                if (links[index].follower_index != links[link_index].master_index) continue;
                if (!visited[index]) return true;
            }
            return false;
        }

        internal bool prepare(double[] current, double[] lower, double[] upper,
            int joint_count, double[] target)
        {
            Invariant.require(sealed_graph, "Only validated graphs may prepare writes.");
            Invariant.require(joint_count <= Limits.joints_max, "Joint capacity respected.");
            Invariant.require(current.Length == joint_count, "Complete current vector.");
            Invariant.require(target.Length >= joint_count, "Target vector capacity.");
            Invariant.require(lower.Length == joint_count, "Complete lower limits.");
            Invariant.require(upper.Length == joint_count, "Complete upper limits.");
            for (int index = 0; index < joint_count; index++)
            {
                if (!finite(current[index])) return false;
                if (!finite(lower[index])) return false;
                if (!finite(upper[index])) return false;
                if (lower[index] > upper[index]) return false;
                target[index] = current[index];
            }
            for (int index = 0; index < count; index++)
            {
                Link link = links[order[index]];
                double value = target[link.master_index];
                if (value < lower[link.follower_index]) return false;
                if (value > upper[link.follower_index]) return false;
                target[link.follower_index] = value;
            }
            return true;
        }

        internal static bool finite(double value)
        {
            if (double.IsNaN(value)) return false;
            if (double.IsInfinity(value)) return false;
            return true;
        }

        internal bool roots_changed(double[] current, double[] expected,
            double[] tolerance, int joint_count)
        {
            Invariant.require(sealed_graph, "Validated graph owns target comparisons.");
            Invariant.require(current.Length == joint_count, "Complete current snapshot.");
            Invariant.require(expected.Length >= joint_count, "Expected snapshot capacity.");
            Invariant.require(tolerance.Length >= joint_count, "Tolerance vector capacity.");
            for (int index = 0; index < count; index++)
            {
                int master = links[index].master_index;
                if (is_follower(master)) continue;
                if (!finite(current[master])) return true;
                if (Math.Abs(current[master] - expected[master]) > tolerance[master]) return true;
            }
            return false;
        }

        internal bool is_follower(int joint_index)
        {
            Invariant.require(joint_index >= 0, "Joint index nonnegative.");
            Invariant.require(joint_index < Limits.joints_max, "Joint index bounded.");
            for (int index = 0; index < count; index++)
            {
                if (links[index].follower_index == joint_index) return true;
            }
            return false;
        }

        internal static double to_controller(double value_si, bool prismatic)
        {
            Invariant.require(finite(value_si), "Finite SI coordinate.");
            double value = prismatic ? value_si * 1000.0 : value_si * 180.0 / Math.PI;
            Invariant.require(finite(value), "Finite controller coordinate.");
            return value;
        }
    }
}
