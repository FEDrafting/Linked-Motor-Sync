using System;
using System.Diagnostics;
using System.Reflection;
using System.Runtime.InteropServices;
using LinkedMotorSync;

internal static class CoreTests
{
    private static int passed;

    [DllImport("wer.dll")]
    private static extern int WerSetFlags(uint flags);

    public static int Main(string[] arguments)
    {
        if (arguments.Length == 1)
        {
            WerSetFlags(32);
            try { Invariant.require(false, "Expected child-process invariant failure."); }
            catch (Exception) { return 0; }
            return 0;
        }
        try
        {
            Limits.validate();
            run("M1DM2 -> M3DM2 discovery by configuration name", configured_names);
            run("Controller raw indices map through noncontiguous active joints", axis_mapping);
            run("Gantry follower copies master and preserves Y/Z", gantry_copy);
            run("Several followers use one master", multiple_followers);
            run("Shuffled chains are resolved without recursion", chained_links);
            run("Cycles reject the graph", reject_cycle);
            run("Self-links reject the graph", reject_self);
            run("Duplicate follower writers reject the graph", reject_duplicate);
            run("Out-of-range joint references reject the graph", reject_index);
            run("Follower limits reject invalid targets", reject_limit);
            run("Nonfinite input never reaches a controller write", reject_nonfinite);
            run("Linear and angular controller conversions", unit_conversion);
            run("Drag burst coalesces without losing the last event", drag_burst);
            run("Own SDK notifications do not recurse", own_notification);
            run("Suspend/reset discards old-session work", session_reset);
            run("Reset graph permits rediscovery after reconnect", rediscovery);
            run("New drag target supersedes an earlier verification target", newer_drag_target);
            run("Follower-chain propagation is not a new user drag", chain_verification_target);
            run("A held mouse blocks writes even when the drag is stationary", held_mouse);
            run("Release and final joint events must settle before writes", release_settles);
            run("Position trace retains a fixed chronological window", bounded_position_trace);
            run("Trace replay repairs graphics without repeating a correct VC commit", trace_replay);
            run("Live follower preview cannot authorize a held-mouse controller write", live_preview);
            run("Randomized DAGs preserve all unrelated joints", randomized_graphs);
            run("Release invariant is fatal in an isolated child process", release_invariant);
            Console.WriteLine("PASS: " + passed + " test scenarios.");
            return 0;
        }
        catch (Exception error)
        {
            Console.Error.WriteLine("FAIL: " + error);
            return 1;
        }
    }

    private static void run(string name, Action test)
    {
        test();
        passed++;
        Console.WriteLine("PASS: " + name);
    }

    private static void expect(bool condition, string message)
    {
        if (!condition) throw new InvalidOperationException(message);
    }

    private static void configured_names()
    {
        string[] names = { "M7DM1", "M1DM2", "M5DM2", "M3DM2" };
        expect(AxisMap.named_joint_index(names, 4, "M1DM2") == 1, "Master name.");
        expect(AxisMap.named_joint_index(names, 4, "M3DM2") == 3, "Follower name.");
        expect(AxisMap.named_joint_index(names, 4, "MISSING") == -1, "Missing master.");
        expect(AxisMap.named_joint_index(names, 4, "m1dm2") == -1, "Exact config identity.");
    }

    private static void axis_mapping()
    {
        int[] active = { 1, 3, 5, 7 };
        expect(AxisMap.active_index(active, 0) == 0, "First joint.");
        expect(AxisMap.active_index(active, 6) == 3, "Fourth active joint.");
        expect(AxisMap.active_index(active, -1) == -1, "Locked logical axis is not an index.");
        expect(AxisMap.active_index(active, 1) == -1, "Inactive raw joint.");
    }

    private static LinkGraph graph(int master_index, int follower_index, int joint_count)
    {
        LinkGraph result = new LinkGraph();
        result.add(master_index, follower_index);
        expect(result.seal(joint_count), "Valid graph seals.");
        return result;
    }

    private static void gantry_copy()
    {
        LinkGraph result = graph(1, 3, 4);
        double[] current = { 0.039341412, 0.004330936, -0.4, 0.0 };
        double[] target = new double[Limits.joints_max];
        expect(result.prepare(current, new double[] { 0, 0, -1.23, 0 },
            new double[] { 3.25, 6.95, 0, 6.95 }, 4, target), "Valid gantry target.");
        expect(target[3] == current[1], "Follower copies master in meters.");
        expect(target[0] == current[0], "Y preserved.");
        expect(target[2] == current[2], "Z preserved.");
        expect(current[3] == 0, "Input snapshot remains unchanged.");
    }

    private static void multiple_followers()
    {
        LinkGraph result = new LinkGraph();
        result.add(0, 1);
        result.add(0, 2);
        expect(result.seal(3), "Two followers seal.");
        double[] target = new double[3];
        expect(result.prepare(new double[] { 2, 0, 0 }, new double[] { 0, 0, 0 },
            new double[] { 10, 10, 10 }, 3, target), "Two follower preparation.");
        expect(target[1] == 2 && target[2] == 2, "Both followers match.");
    }

    private static void chained_links()
    {
        LinkGraph result = new LinkGraph();
        result.add(1, 2);
        result.add(0, 1);
        expect(result.seal(3), "Chain seals.");
        double[] target = new double[3];
        expect(result.prepare(new double[] { 7, 8, 9 }, new double[] { 0, 0, 0 },
            new double[] { 10, 10, 10 }, 3, target), "Chain prepares.");
        expect(target[2] == 7, "Producer updates before consumer.");
    }

    private static void reject_cycle()
    {
        LinkGraph result = new LinkGraph();
        result.add(0, 1);
        result.add(1, 0);
        expect(!result.seal(2), "Cycle rejected.");
        expect(!result.sealed_graph, "Rejected graph cannot prepare a write.");
    }

    private static void reject_self()
    {
        LinkGraph result = new LinkGraph();
        result.add(0, 0);
        expect(!result.seal(1), "Self link rejected.");
    }

    private static void reject_duplicate()
    {
        LinkGraph result = new LinkGraph();
        result.add(0, 2);
        result.add(1, 2);
        expect(!result.seal(3), "Two writers rejected.");
    }

    private static void reject_index()
    {
        LinkGraph result = new LinkGraph();
        result.add(0, 4);
        expect(!result.seal(4), "One-past-end rejected.");
    }

    private static void reject_limit()
    {
        LinkGraph result = graph(0, 1, 2);
        double[] target = new double[2];
        expect(!result.prepare(new double[] { 11, 0 }, new double[] { 0, 0 },
            new double[] { 20, 10 }, 2, target), "Above follower limit rejected.");
        expect(!result.prepare(new double[] { -1, 0 }, new double[] { -20, 0 },
            new double[] { 20, 10 }, 2, target), "Below follower limit rejected.");
        expect(result.prepare(new double[] { 10, 0 }, new double[] { 0, 0 },
            new double[] { 20, 10 }, 2, target), "Exact bound accepted.");
    }

    private static void reject_nonfinite()
    {
        LinkGraph result = graph(0, 1, 2);
        double[] target = new double[2];
        expect(!result.prepare(new double[] { double.NaN, 0 }, new double[] { 0, 0 },
            new double[] { 20, 10 }, 2, target), "NaN rejected.");
        expect(!result.prepare(new double[] { double.PositiveInfinity, 0 },
            new double[] { 0, 0 }, new double[] { 20, 10 }, 2, target), "Infinity rejected.");
        expect(!result.prepare(new double[] { 1, 0 }, new double[] { 0, double.NaN },
            new double[] { 20, 10 }, 2, target), "Nonfinite limits rejected.");
        expect(!result.prepare(new double[] { 1, 0 }, new double[] { 0, 10 },
            new double[] { 20, 0 }, 2, target), "Reversed limits rejected.");
    }

    private static void unit_conversion()
    {
        expect(Math.Abs(LinkGraph.to_controller(1.25, true) - 1250) < 1e-10, "Meters to mm.");
        expect(Math.Abs(LinkGraph.to_controller(Math.PI, false) - 180) < 1e-10,
            "Radians to degrees.");
        expect(LinkGraph.to_controller(-0.25, true) == -250, "Negative linear coordinate.");
    }

    private static void drag_burst()
    {
        WorkSignal work = new WorkSignal();
        for (int index = 0; index < 10000; index++) work.signal();
        expect(work.take(), "Burst results in one work item.");
        expect(!work.take(), "No unbounded backlog.");
        work.signal();
        expect(work.take(), "Final event after prior consume is preserved.");
    }

    private static void own_notification()
    {
        WorkSignal work = new WorkSignal();
        work.emitting = true;
        for (int index = 0; index < 1000; index++) work.signal();
        work.emitting = false;
        expect(!work.take(), "Own callback produces no recursive write.");
        work.signal();
        expect(work.take(), "Later external event is accepted.");
    }

    private static void session_reset()
    {
        WorkSignal work = new WorkSignal();
        work.signal();
        work.reset();
        expect(!work.take(), "Old controller/session work discarded.");
        work.signal();
        expect(work.take(), "New session accepts work.");
    }

    private static void rediscovery()
    {
        LinkGraph result = graph(0, 1, 2);
        result.reset();
        expect(result.count == 0, "Old links cleared.");
        expect(!result.sealed_graph, "Old validation discarded.");
        result.add(1, 0);
        expect(result.seal(2), "New mapping validates.");
        expect(result.links[0].master_index == 1, "New owner direction retained.");
    }

    private static void newer_drag_target()
    {
        LinkGraph result = graph(1, 3, 4);
        double[] expected = { 0.039341412, 1.906167292, 0, 1.906167292 };
        double[] current = { 0.039341412, 0, 0, 1.906167292 };
        double[] tolerance = { 0.00001, 0.00001, 0.00001, 0.00001 };
        expect(result.roots_changed(current, expected, tolerance, 4),
            "Returning master to zero retires the old 1906 mm verification target.");
        expect(result.prepare(current, new double[] { 0, 0, -1.23, 0 },
            new double[] { 3.25, 6.95, 0, 6.95 }, 4, expected), "Latest drag target prepares.");
        expect(expected[3] == 0, "Latest master position wins.");
        expect(!result.roots_changed(current, expected, tolerance, 4),
            "Unchanged master retains the verification deadline even if follower differs.");
        current[1] = 0.000001;
        expect(!result.roots_changed(current, expected, tolerance, 4),
            "Sub-tolerance noise cannot postpone a genuine verification timeout.");
    }

    private static void chain_verification_target()
    {
        LinkGraph result = new LinkGraph();
        result.add(1, 2);
        result.add(0, 1);
        expect(result.seal(3), "Shuffled chain validates.");
        double[] expected = { 2, 2, 2 };
        double[] current = { 2, 0, 0 };
        double[] tolerance = { 0.00001, 0.00001, 0.00001 };
        expect(!result.roots_changed(current, expected, tolerance, 3),
            "Intermediate follower lag is checked against the original deadline.");
        current[0] = 3;
        expect(result.roots_changed(current, expected, tolerance, 3),
            "Only movement of the independent master supersedes a chain target.");
    }

    private static void held_mouse()
    {
        InteractionGate gate = new InteractionGate();
        gate.observe_joint(0);
        expect(!gate.can_commit(10000, true), "A stationary held drag cannot commit.");
        expect(!gate.can_commit(50000, true), "Long pause with button held cannot commit.");
        expect(!gate.can_commit(50149, false), "Release still waits for settling.");
        expect(gate.can_commit(50150, false), "Settled release permits a later commit.");
    }

    private static void release_settles()
    {
        InteractionGate gate = new InteractionGate();
        gate.observe_mouse(1000);
        uint drag_version = gate.version;
        gate.observe_joint(1100);
        expect(!gate.can_commit(1249, false), "Final joint notification extends the quiet period.");
        expect(gate.can_commit(1250, false), "Final pose is eligible after the quiet period.");
        expect(gate.version == drag_version, "Joint notifications do not impersonate a new drag.");
        gate.observe_mouse(1300);
        expect(gate.version != drag_version, "New input invalidates old readback verification.");
        expect(!gate.can_commit(1300, false), "An old verification cannot immediately commit.");
    }

    private static void bounded_position_trace()
    {
        PositionTrace trace = new PositionTrace();
        for (int index = 0; index < PositionTrace.capacity + 10; index++)
        {
            PositionSample sample = new PositionSample();
            sample.time_ms = index;
            sample.phase = TracePhase.ControllerReadback;
            sample.master_name = "M1DM2";
            sample.follower_name = "M3DM2";
            sample.master_si = index;
            sample.follower_si = index;
            sample.prismatic = true;
            sample.operation = index;
            trace.record(ref sample);
        }
        expect(trace.count == PositionTrace.capacity, "Trace cannot grow beyond its fixed ring.");
        PositionSample oldest;
        PositionSample newest;
        trace.read(0, out oldest);
        trace.read(trace.count - 1, out newest);
        expect(oldest.time_ms == 10, "Oldest retained sample follows ring wrap.");
        expect(newest.time_ms == PositionTrace.capacity + 9, "Newest event retained.");
        expect(newest.phase == TracePhase.ControllerReadback, "Source remains distinguishable.");
        expect(newest.operation == PositionTrace.capacity + 9, "Commit correlation retained.");
    }

    private static void trace_replay()
    {
        const double requested = 4972.838879;
        double station_follower = 0;
        double controller_follower = 401.718597;
        int controller_commits = 0;
        SyncAction first = SyncDecision.choose(station_follower == requested,
            Math.Abs(controller_follower - requested) <= 0.01);
        expect(first == SyncAction.CommitController, "Initial stale controller needs one commit.");
        controller_commits++;
        controller_follower = 4972.838867;
        SyncAction after_feedback = SyncDecision.choose(station_follower == requested,
            Math.Abs(controller_follower - requested) <= 0.01);
        expect(after_feedback == SyncAction.RepairStation,
            "A graphical zero after successful readback is a station-only repair.");
        station_follower = requested;
        expect(controller_commits == 1, "The second controller commit is eliminated.");
        expect(SyncDecision.choose(station_follower == requested,
            Math.Abs(controller_follower - requested) <= 0.01) == SyncAction.Verify,
            "Repaired station and correct controller need no further write.");
        expect(SyncDecision.choose(true, false) == SyncAction.CommitController,
            "A correct graphic cannot conceal an incorrect controller value.");
    }

    private static void live_preview()
    {
        LinkGraph result = graph(1, 3, 4);
        InteractionGate gate = new InteractionGate();
        double[] current = { 0.039, 4.972838879, 0, 0.401718597 };
        double[] preview = new double[Limits.joints_max];
        expect(result.prepare(current, new double[] { 0, 0, -1.23, 0 },
            new double[] { 3.25, 6.95, 0, 6.95 }, 4, preview), "Local preview within limits.");
        expect(preview[3] == current[1], "Station follower follows the dragged master.");
        expect(preview[0] == current[0], "Local preview retains unrelated joints.");
        expect(!gate.can_commit(1000, true), "Held mouse still prohibits a controller commit.");
        expect(current[3] == 0.401718597, "Preview preparation preserves the source snapshot.");
    }

    private static void randomized_graphs()
    {
        Random random = new Random(7212026);
        double[] lower = new double[Limits.joints_max];
        double[] upper = new double[Limits.joints_max];
        double[] current = new double[Limits.joints_max];
        double[] target = new double[Limits.joints_max];
        LinkGraph result = new LinkGraph();
        for (int iteration = 0; iteration < 2000; iteration++)
        {
            result.reset();
            for (int index = 0; index < Limits.joints_max; index++)
            {
                current[index] = random.NextDouble();
                upper[index] = 1;
            }
            for (int follower = Limits.joints_max - 1; follower > 0; follower--)
            {
                result.add(random.Next(follower), follower);
            }
            expect(result.seal(Limits.joints_max), "Random DAG seals.");
            expect(result.prepare(current, lower, upper, Limits.joints_max, target),
                "Random DAG prepares within bounds.");
            expect(target[0] == current[0], "Independent root preserved.");
            for (int index = 0; index < result.count; index++)
            {
                Link link = result.links[index];
                expect(target[link.follower_index] == target[link.master_index], "Link invariant.");
            }
        }
    }

    private static void release_invariant()
    {
        ProcessStartInfo options = new ProcessStartInfo(
            Assembly.GetExecutingAssembly().Location, "--invariant-failure");
        options.UseShellExecute = false;
        options.CreateNoWindow = true;
        options.RedirectStandardOutput = true;
        options.RedirectStandardError = true;
        using (Process child = Process.Start(options))
        {
            if (!child.WaitForExit(5000))
            {
                child.Kill();
                throw new InvalidOperationException("Invariant child did not exit.");
            }
            expect(child.ExitCode != 0, "Release invariant cannot return successfully.");
        }
    }
}
