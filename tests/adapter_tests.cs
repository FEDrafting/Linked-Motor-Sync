using System;
using System.Collections.Generic;
using System.Reflection;
using System.Threading.Tasks;
using System.Windows.Forms;
using ABB.Robotics.Controllers;
using ABB.Robotics.Controllers.ConfigurationDomain;
using ABB.Robotics.Controllers.MotionDomain;
using ABB.Robotics.Controllers.RapidDomain;
using ABB.Robotics.RobotStudio;
using ABB.Robotics.RobotStudio.Stations;
using ABB.Robotics.RobotStudio.Stations.Forms;
using LinkedMotorSync;

internal sealed class AdapterFixture : IDisposable
{
    internal readonly Station station = new Station();
    internal readonly Mechanism mechanism = new Mechanism();
    internal readonly Controller controller = new Controller();
    internal readonly MechanicalUnit unit = new MechanicalUnit();
    internal readonly RsIrc5Controller reference = new RsIrc5Controller();
    internal readonly GraphicControl graphic = new GraphicControl();
    internal readonly List<string> messages = new List<string>();
    internal readonly Synchronizer runtime;
    internal int preview_requests;
    internal Binding binding { get { return runtime.discovery.bindings[0]; } }

    internal AdapterFixture()
    {
        Controller.Registry.Clear();
        Control.MouseButtons = MouseButtons.None;
        Simulator.State = SimulationState.Stopped;
        Station.IsLoading = false;
        Station.ActiveStation = station;
        GraphicControl.ActiveGraphicControl = graphic;
        mechanism.Name = "XYZ_Gantry";
        mechanism.UniqueId = Guid.NewGuid();
        mechanism.Active = new int[] { 1, 2, 3, 4 };
        mechanism.Types = new JointType[] { JointType.Prismatic, JointType.Prismatic,
            JointType.Prismatic, JointType.Prismatic };
        mechanism.Lower = new double[] { 0, 0, -1.23, 0 };
        mechanism.Upper = new double[] { 3.25, 6.95, 0, 6.95 };
        mechanism.Values = new double[] { 0.039, 0.4, -1.2, 0.4 };
        mechanism.Unit = unit;
        unit.Name = mechanism.Name;
        unit.NumberOfAxes = 4;
        set_readback(0.4, 0.4);
        controller.IsVirtual = true;
        controller.Connected = true;
        controller.StartTime = new DateTime(2026, 1, 1);
        controller.MotionSystem.MechanicalUnits.Add(unit);
        Instance master = joint("M1DM2", 7, "");
        Instance follower = joint("M3DM2", 10, master.Name);
        controller.Configuration.MotionControl["JOINT"] = new ConfigurationType
            { Instances = new Instance[] { master, follower } };
        Guid id = Guid.NewGuid();
        reference.Name = "Virtual";
        reference.SystemId = id.ToString();
        reference.SystemState = SystemState.Started;
        reference.MechanicalUnits.Add(new RsMechanicalUnit { Name = mechanism.Name,
            Mechanism = mechanism, Logical = new int[] { 8, 7, 9, -1 },
            Indices = new int[] { 0, 1, 2, 3 } });
        reference.MechanicalUnits.Add(new RsMechanicalUnit { Name = "M3DM2",
            Mechanism = mechanism, Logical = new int[] { 10 }, Indices = new int[] { 3 } });
        station.Irc5Controllers.Add(reference);
        Controller.Registry[id] = controller;
        runtime = new Synchronizer(messages.Add);
        runtime.preview_requested = delegate { preview_requests++; };
        runtime.tick();
        runtime.tick();
    }

    private static Instance joint(string name, int axis, string master)
    {
        Instance result = new Instance { Name = name };
        result.Attributes["logical_axis"] = axis;
        result.Attributes["follower_to_joint"] = master;
        return result;
    }

    internal void set_readback(double master, double follower)
    {
        JointTarget value = new JointTarget();
        value.ExtAx.Eax_a = 39;
        value.ExtAx.Eax_b = master * 1000;
        value.ExtAx.Eax_c = -1200;
        value.ExtAx.Eax_d = follower * 1000;
        unit.Position = value;
    }

    internal static void set_private(object owner, string name, object value)
    {
        owner.GetType().GetField(name, BindingFlags.Instance | BindingFlags.NonPublic)
            .SetValue(owner, value);
    }

    internal void settle()
    {
        // Simulate the end of the quiet period without sleeps or changes to the pending work.
        set_private(runtime.interaction, "not_before_ms", 0L);
    }

    internal void health_check()
    {
        set_private(runtime, "health_next_ms", 0L);
        runtime.tick();
    }

    internal void start_commit()
    {
        mechanism.Values[1] = 0.8;
        set_readback(0.8, 0.4);
        mechanism.Notify();
        runtime.preview_tick();
        settle();
        runtime.tick();
    }

    public void Dispose()
    {
        runtime.cancel_visual_batch();
        if (binding.operation != null && !binding.operation.IsCompleted)
            throw new InvalidOperationException("Test leaked an incomplete SDK task.");
        runtime.tick();
        runtime.discovery.release();
        Station.ActiveStation = null;
        GraphicControl.ActiveGraphicControl = null;
        Control.MouseButtons = MouseButtons.None;
        Simulator.State = SimulationState.Stopped;
    }
}

internal static class AdapterTests
{
    private static int passed;

    public static int Main()
    {
        try
        {
            run("Changed joint count is an operational failure", changed_count);
            run("Same-size active mask changes invalidate the graph", changed_mask);
            run("Changed joint types invalidate cached units", changed_type);
            run("Changed limits invalidate cached targets", changed_limit);
            run("Definition health check rebuilds compatible mappings", definition_refresh);
            run("Pose-dependent limits do not masquerade as definition changes", evaluated_limits);
            run("Feedback cannot postpone verification timeout or redraw cleanup", verify_timeout);
            run("Correct readback completes while feedback keeps arriving", verify_feedback);
            run("Station repair respects newly evaluated follower limits", repair_limits);
            run("RAPID suspension cleans up an outstanding commit", suspend_pending);
            run("First edit after RAPID stops survives resumption", resume_rapid);
            run("First edit after simulation stops survives resumption", resume_simulation);
            run("Stopped VC does not rescan or clear another binding's failure", stopped_controller);
            run("Same-count controller replacement triggers rediscovery", replace_controller);
            run("Disconnect stays stable and reconnection rebuilds bindings", reconnect);
            run("Station close releases subscriptions; reopen rediscovers", station_reopen);
            run("SDK notification errors are handled by the dispatcher", notification_error);
            run("Held mouse cancels old verification without another write", held_mouse);
            run("Timed-out task retains its owners until completion", pending_timeout);
            Console.WriteLine("PASS: " + passed + " adapter scenarios (SDK doubles only).");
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

    private static void rejected_layout(AdapterFixture value)
    {
        value.mechanism.Notify();
        value.runtime.preview_tick();
        expect(value.binding.failed, "Layout change must disable stale binding.");
        expect(value.mechanism.ControllerWrites == 0, "No stale controller write.");
        expect(value.mechanism.StationWrites == 0, "No stale station write.");
    }

    private static void changed_count()
    {
        using (AdapterFixture value = new AdapterFixture())
        {
            value.mechanism.Active = new int[] { 1, 2, 3 };
            value.mechanism.Values = new double[] { 0.039, 0.4, -1.2 };
            rejected_layout(value);
        }
    }

    private static void changed_mask()
    {
        using (AdapterFixture value = new AdapterFixture())
        {
            value.mechanism.Active[3] = 5;
            rejected_layout(value);
            value.health_check();
            expect(value.runtime.discovery.binding_count == 0, "Inactive follower is rejected.");
        }
    }

    private static void changed_type()
    {
        using (AdapterFixture value = new AdapterFixture())
        {
            value.mechanism.Types[3] = JointType.Revolute;
            rejected_layout(value);
        }
    }

    private static void changed_limit()
    {
        using (AdapterFixture value = new AdapterFixture())
        {
            value.mechanism.Upper[3] = 0.3;
            rejected_layout(value);
        }
    }

    private static void definition_refresh()
    {
        using (AdapterFixture value = new AdapterFixture())
        {
            value.mechanism.Upper[3] = 6.0;
            value.health_check();
            expect(!value.binding.failed, "Compatible new definition is discovered.");
            expect(value.binding.upper[3] == 6.0, "Limits snapshot was replaced.");
            expect(value.controller.ConnectCount == 2, "Exactly one rescan.");
            value.health_check();
            expect(value.controller.ConnectCount == 2, "Stable definition does not rescan.");
        }
    }

    private static void verify_timeout()
    {
        using (AdapterFixture value = new AdapterFixture())
        {
            value.start_commit();
            value.runtime.tick();
            expect(value.binding.verifying && value.graphic.SuspendRedraw, "Commit awaits readback.");
            value.binding.verify_deadline_ms = value.runtime.clock.ElapsedMilliseconds - 1;
            value.binding.readback_next_ms = 0;
            value.mechanism.Notify();
            value.runtime.tick();
            expect(value.binding.failed, "Timeout checked despite unsettled input.");
            expect(!value.graphic.SuspendRedraw, "Timeout releases redraw.");
            expect(value.mechanism.ControllerWrites == 1, "No retry after failed readback.");
        }
    }

    private static void evaluated_limits()
    {
        using (AdapterFixture value = new AdapterFixture())
        {
            value.mechanism.EvaluatedLimitShift = -0.1;
            value.mechanism.Notify();
            value.runtime.preview_tick();
            expect(!value.binding.failed, "Evaluated limits are not definition identity.");
            expect(value.binding.upper[3] == 6.95 - 0.1, "Current evaluated limits are refreshed.");
            value.health_check();
            expect(value.controller.ConnectCount == 1, "Pose-dependent limits do not rescan.");
        }
    }

    private static void verify_feedback()
    {
        using (AdapterFixture value = new AdapterFixture())
        {
            value.start_commit();
            value.set_readback(0.8, 0.8);
            value.mechanism.Notify();
            value.runtime.tick();
            expect(value.binding.validated && !value.binding.verifying, "Readback completes.");
            expect(!value.graphic.SuspendRedraw, "Successful verification releases redraw.");
            expect(value.mechanism.Values[0] == 0.039 && value.mechanism.Values[2] == -1.2,
                "Unrelated coordinates preserved.");
            expect(value.mechanism.ControllerWrites == 1, "Exactly one commit.");
        }
    }

    private static void suspend_pending()
    {
        using (AdapterFixture value = new AdapterFixture())
        {
            TaskCompletionSource<bool> pending = new TaskCompletionSource<bool>();
            value.mechanism.PendingCommit = pending.Task;
            value.start_commit();
            value.controller.Rapid.ExecutionStatus = ExecutionStatus.Running;
            value.runtime.tick();
            expect(value.binding.suspended, "Suspension observed during pending task.");
            expect(!value.graphic.SuspendRedraw, "Execution restores redraw immediately.");
            expect(value.controller.DisposeCount == 0, "Pending task retains owner.");
            pending.SetResult(true);
            value.runtime.tick();
            expect(!value.binding.verifying, "Execution cannot trigger verification repair.");
        }
    }

    private static void repair_limits()
    {
        using (AdapterFixture value = new AdapterFixture())
        {
            value.start_commit();
            value.set_readback(0.8, 0.8);
            value.mechanism.Values[3] = 0;
            value.mechanism.EvaluatedLimitShift = -6.3;
            int station_writes = value.mechanism.StationWrites;
            value.runtime.tick();
            expect(value.binding.failed, "Repair outside newly evaluated limits is rejected.");
            expect(value.mechanism.StationWrites == station_writes, "No invalid station repair.");
            expect(!value.graphic.SuspendRedraw, "Rejected repair restores redraw.");
        }
    }

    private static void resume_rapid() { resume(false); }
    private static void resume_simulation() { resume(true); }

    private static void resume(bool simulation)
    {
        using (AdapterFixture value = new AdapterFixture())
        {
            if (simulation) Simulator.State = SimulationState.Running;
            else value.controller.Rapid.ExecutionStatus = ExecutionStatus.Running;
            value.runtime.tick();
            value.mechanism.Notify();
            expect(!value.binding.work.take(), "Execution event discarded at arrival.");
            if (simulation) Simulator.State = SimulationState.Stopped;
            else value.controller.Rapid.ExecutionStatus = ExecutionStatus.Stopped;
            value.mechanism.Values[1] = 1.0;
            value.set_readback(1.0, 0.4);
            value.mechanism.Notify();
            value.runtime.preview_tick();
            value.runtime.tick();
            expect(!value.binding.suspended, "Resumption observed before input settles.");
            expect(value.binding.work.take(), "Fresh post-stop edit preserved.");
            value.binding.work.signal();
            value.settle();
            value.runtime.tick();
            expect(value.mechanism.ControllerWrites == 1, "Fresh edit reaches controller.");
        }
    }

    private static void stopped_controller()
    {
        using (AdapterFixture value = new AdapterFixture())
        {
            value.station.Irc5Controllers.Add(new RsIrc5Controller { Name = "Stopped VC",
                SystemId = Guid.NewGuid().ToString(), SystemState = SystemState.Stopped });
            value.health_check();
            expect(value.runtime.discovery.slot_count == 2, "Both controller states tracked.");
            value.runtime.fail(value.binding, "Test readback failure.");
            int connects = value.controller.ConnectCount;
            value.health_check();
            value.health_check();
            expect(value.controller.ConnectCount == connects, "No repeated rediscovery.");
            expect(value.binding.failed, "Failure latch survives stable health checks.");
        }
    }

    private static void replace_controller()
    {
        using (AdapterFixture value = new AdapterFixture())
        {
            RsIrc5Controller replacement = new RsIrc5Controller { Name = value.reference.Name,
                SystemId = value.reference.SystemId, SystemState = SystemState.Started };
            replacement.MechanicalUnits.AddRange(value.reference.MechanicalUnits);
            value.station.Irc5Controllers[0] = replacement;
            value.health_check();
            expect(value.runtime.discovery.slots[0].station_controller == replacement,
                "Controller identity change discovered despite identical count/mappings.");
        }
    }

    private static void reconnect()
    {
        using (AdapterFixture value = new AdapterFixture())
        {
            value.controller.Connected = false;
            value.health_check();
            int connects = value.controller.ConnectCount;
            value.health_check();
            expect(value.controller.ConnectCount == connects, "Stable disconnect does not rescan.");
            value.controller.Connected = true;
            value.controller.StartTime = value.controller.StartTime.AddMinutes(1);
            value.health_check();
            expect(value.runtime.discovery.binding_count == 1, "Reconnection rediscovers links.");
            expect(!value.binding.failed, "Old failed/disconnected session cleared.");
        }
    }

    private static void station_reopen()
    {
        using (AdapterFixture value = new AdapterFixture())
        {
            Binding old = value.binding;
            Station.ActiveStation = null;
            value.runtime.tick();
            expect(value.runtime.discovery.binding_count == 0, "Station close releases mappings.");
            value.mechanism.Notify();
            expect(!old.work.take(), "Closed mechanism no longer has callbacks.");
            expect(value.controller.DisposeCount == 1, "Connection released once.");
            Station.ActiveStation = value.station;
            value.runtime.tick();
            expect(value.runtime.discovery.binding_count == 1, "Reopen discovers links again.");
            int requests = value.preview_requests;
            value.mechanism.Notify();
            expect(value.preview_requests == requests + 1, "Reopen subscribes exactly once.");
        }
    }

    private static void notification_error()
    {
        using (AdapterFixture value = new AdapterFixture())
        {
            value.controller.Rapid.ThrowOnRead = true;
            value.mechanism.Notify();
            value.controller.Rapid.ThrowOnRead = false;
            value.runtime.tick();
            expect(value.binding.failed, "Callback SDK error is reported by the dispatcher.");
            expect(value.binding.status.Contains("Joint notification failed"), "Clear diagnostic.");
        }
    }

    private static void held_mouse()
    {
        using (AdapterFixture value = new AdapterFixture())
        {
            value.start_commit();
            Control.MouseButtons = MouseButtons.Left;
            value.runtime.tick();
            expect(!value.binding.verifying, "Mouse input supersedes old verification.");
            expect(!value.graphic.SuspendRedraw, "Mouse input releases redraw.");
            value.runtime.tick();
            expect(value.mechanism.ControllerWrites == 1, "No extra write while mouse held.");
        }
    }

    private static void pending_timeout()
    {
        using (AdapterFixture value = new AdapterFixture())
        {
            TaskCompletionSource<bool> pending = new TaskCompletionSource<bool>();
            value.mechanism.PendingCommit = pending.Task;
            value.start_commit();
            value.binding.operation_started_ms = value.runtime.clock.ElapsedMilliseconds - 5001;
            value.runtime.tick();
            expect(value.binding.failed && !value.graphic.SuspendRedraw, "Timeout cleans up view.");
            value.runtime.refresh_requested = true;
            value.runtime.tick();
            expect(value.controller.DisposeCount == 0, "Refresh cannot dispose pending task owner.");
            pending.SetResult(true);
            value.mechanism.PendingCommit = null;
            value.runtime.tick();
            expect(value.controller.DisposeCount == 1, "Owners released after completion.");
        }
    }
}
