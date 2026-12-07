using System;
using System.Diagnostics;
using System.Windows.Forms;
using ABB.Robotics.Controllers.RapidDomain;
using ABB.Robotics.RobotStudio;
using ABB.Robotics.RobotStudio.Stations;

namespace LinkedMotorSync
{
    internal sealed class Synchronizer
    {
        internal readonly Discovery discovery;
        internal readonly Stopwatch clock = Stopwatch.StartNew();
        internal readonly InteractionGate interaction = new InteractionGate();
        internal readonly PositionTrace trace = new PositionTrace();
        private readonly VisualBatch visual = new VisualBatch();
        internal Action preview_requested;
        internal bool enabled = true;
        internal bool refresh_requested = true;
        internal bool changed = true;
        internal string status = "Waiting for an open station.";
        private readonly Action<string> report;
        private Station station;
        private long health_next_ms;
        private bool ticking;
        private bool quarantined;
        private int next_binding_index;

        internal Synchronizer(Action<string> report)
        {
            Invariant.require(report != null, "Diagnostic sink supplied.");
            Limits.validate();
            this.report = report;
            discovery = new Discovery(report, interaction, clock, trace, queue_preview);
        }

        internal void tick()
        {
            Invariant.require(discovery != null, "Discovery state initialized.");
            Invariant.require(clock.IsRunning, "Monotonic clock running.");
            if (ticking) return;
            ticking = true;
            try
            {
                long now_ms = clock.ElapsedMilliseconds;
                if (Control.MouseButtons != MouseButtons.None) visual.end();
                drain_operations(now_ms);
                if (Station.ActiveStation != station) refresh_requested = true;
                if (now_ms >= health_next_ms)
                {
                    health_next_ms = now_ms + Limits.refresh_interval_ms;
                    if (health_changed()) refresh_requested = true;
                }
                if (refresh_requested)
                {
                    if (discovery.active_operation()) return;
                    refresh();
                }
                if (!enabled)
                {
                    visual.end();
                    return;
                }
                if (quarantined) return;
                process_live_previews();
                // Settling gates new writes, never readback deadlines or suspension cleanup.
                bool can_start = interaction.can_commit(now_ms,
                    Control.MouseButtons != MouseButtons.None);
                process_next(now_ms, can_start);
            }
            catch (Exception error)
            {
                quarantined = true;
                visual.end();
                status = "Suspended after SDK error. Use Refresh to retry.";
                report(status + " " + error.Message);
                changed = true;
            }
            finally { ticking = false; }
        }

        private void refresh()
        {
            Invariant.require(!discovery.active_operation(), "No owners released during writes.");
            Invariant.require(refresh_requested, "Explicit refresh request.");
            visual.end();
            discovery.release();
            station = Station.ActiveStation;
            if (station != null)
            {
                if (Station.IsLoading) return;
            }
            discovery.scan(station);
            refresh_requested = false;
            quarantined = false;
            next_binding_index = 0;
            status = station == null ? "Waiting for an open station." : "Monitoring linked motors.";
            report("Discovery: " + discovery.binding_count + " linked mechanism(s).");
            changed = true;
        }

        internal void queue_preview()
        {
            Invariant.require(discovery != null, "Preview request has runtime owner.");
            Invariant.require(clock.IsRunning, "Preview scheduling clock running.");
            if (preview_requested != null) preview_requested();
        }

        internal void preview_tick()
        {
            Invariant.require(discovery != null, "Preview dispatcher has runtime owner.");
            Invariant.require(clock.IsRunning, "Preview dispatcher clock running.");
            if (ticking) return;
            if (!enabled) return;
            if (quarantined) return;
            ticking = true;
            try { process_live_previews(); }
            finally { ticking = false; }
        }

        private void process_live_previews()
        {
            Invariant.require(discovery.binding_count <= Limits.bindings_max,
                "Live preview work bounded by binding capacity.");
            Invariant.require(ticking, "Owned dispatcher controls live previews.");
            for (int index = 0; index < discovery.binding_count; index++)
            {
                Binding binding = discovery.bindings[index];
                if (binding.failed) continue;
                if (!binding.preview_work.take()) continue;
                try
                {
                    if (!ready(binding)) continue;
                    double[] current = binding.current_values();
                    if (!binding.graph.prepare(current, binding.lower, binding.upper,
                        current.Length, binding.preview_target))
                    {
                        throw new InvalidOperationException("Live preview outside limits.");
                    }
                    bool differs = false;
                    for (int pair_index = 0; pair_index < binding.graph.count; pair_index++)
                    {
                        int follower = binding.graph.links[pair_index].follower_index;
                        if (Math.Abs(current[follower] - binding.preview_target[follower])
                            > binding.tolerance[follower]) differs = true;
                        current[follower] = binding.preview_target[follower];
                    }
                    if (!differs) continue;
                    apply_station_values(binding, current, TracePhase.StationLivePreviewRequested);
                    binding.preview_updates = Math.Min(binding.preview_updates + 1, 1000000000);
                    changed = true;
                }
                catch (Exception error) { fail(binding, "Live preview failed: " + error.Message); }
            }
        }

        private bool health_changed()
        {
            Invariant.require(discovery.slot_count <= Limits.controllers_max, "Controller bound.");
            Invariant.require(discovery.binding_count <= Limits.bindings_max, "Binding bound.");
            if (station == null) return false;
            if (station != Station.ActiveStation) return true;
            if (station.Irc5Controllers.Count != discovery.slot_count) return true;
            for (int index = 0; index < discovery.slot_count; index++)
            {
                ControllerSlot slot = discovery.slots[index];
                if (station.Irc5Controllers[index] != slot.station_controller) return true;
                if (slot.station_controller.SystemState != slot.system_state) return true;
                if (slot.system_state != SystemState.Started) continue;
                if (slot.controller == null) continue;
                if (slot.controller.Connected != slot.connected) return true;
                if (!slot.connected) continue;
                if (slot.controller.StartTime != slot.start_time) return true;
                if (Discovery.mapping_fingerprint(slot.station_controller) != slot.mapping_stamp)
                {
                    return true;
                }
            }
            for (int index = 0; index < discovery.binding_count; index++)
            {
                Binding binding = discovery.bindings[index];
                if (!binding.definition_captured) continue;
                if (!binding.definition_matches()) return true;
            }
            return false;
        }

        private bool ready(Binding binding)
        {
            Invariant.require(binding.slot != null, "Binding has controller owner.");
            Invariant.require(binding.mechanism != null, "Binding has mechanism owner.");
            if (Station.ActiveStation != station) return false;
            if (Station.IsLoading) return false;
            if (refresh_requested) return false;
            if (binding.failed) return false;
            if (binding.slot.failed) return false;
            if (!binding.slot.controller.Connected) return false;
            if (!binding.slot.controller.IsVirtual) return false;
            if (binding.slot.station_controller.SystemState != SystemState.Started) return false;
            if (binding.readback_mapping.Mechanism != binding.mechanism) return false;
            return binding.accepts_input();
        }

        private void process_next(long now_ms, bool can_start)
        {
            Invariant.require(now_ms >= 0, "Monotonic timestamp nonnegative.");
            Invariant.require(ticking, "Owned dispatcher schedules binding work.");
            for (int step = 0; step < discovery.binding_count; step++)
            {
                int index = next_binding_index;
                next_binding_index = (index + 1) % discovery.binding_count;
                Binding binding = discovery.bindings[index];
                if (binding.failed) continue;
                if (binding.input_version != interaction.version)
                {
                    binding.input_version = interaction.version;
                    if (binding.verifying)
                    {
                        if (visual.owner == binding) visual.end();
                        binding.verifying = false;
                        binding.work.signal();
                    }
                }
                try
                {
                    if (binding.input_error != null) throw new InvalidOperationException(
                        "Joint notification failed: " + binding.input_error);
                    if (!ready(binding))
                    {
                        if (visual.owner == binding) visual.end();
                        if (!binding.suspended) changed = true;
                        binding.suspended = true;
                        binding.verifying = false;
                        binding.work.reset();
                        binding.preview_work.reset();
                        continue;
                    }
                    if (binding.suspended)
                    {
                        // Execution events were rejected at arrival; a later edit must survive.
                        binding.suspended = false;
                        changed = true;
                    }
                    if (binding.operation != null) continue;
                    if (binding.verifying)
                    {
                        verify(binding, now_ms);
                        continue;
                    }
                    if (discovery.active_operation()) continue;
                    if (visual.owner != null) continue;
                    if (!can_start) continue;
                    if (!binding.take_dirty()) continue;
                    prepare_write(binding, now_ms);
                }
                catch (Exception error) { fail(binding, error.Message); }
            }
        }

        private void prepare_write(Binding binding, long now_ms)
        {
            Invariant.require(binding.graph.sealed_graph, "Graph validated before write.");
            Invariant.require(binding.operation == null, "No overlapping operation.");
            double[] current = binding.current_values();
            int count = binding.joint_count;
            if (!binding.graph.prepare(
                current, binding.lower, binding.upper, count, binding.expected))
            {
                throw new InvalidOperationException("Nonfinite target or follower limit exceeded.");
            }
            JointTarget position = binding.readback_unit.GetPosition();
            if (!controller_masters_match(binding, current, position))
            {
                binding.status = "Waiting for RobotStudio to commit the master position.";
                binding.work.signal();
                changed = true;
                return;
            }
            SyncAction action = SyncDecision.choose(!requires_write(binding, current),
                followers_match(binding, position));
            if (action != SyncAction.CommitController)
            {
                if (action == SyncAction.RepairStation) repair_station(binding, current);
                begin_verification(binding, now_ms);
                return;
            }
            if (!ready(binding)) return;
            if (!interaction.can_commit(clock.ElapsedMilliseconds,
                Control.MouseButtons != MouseButtons.None))
            {
                binding.work.signal();
                return;
            }
            submit_controller_write(binding, current, now_ms);
        }

        private void submit_controller_write(Binding binding, double[] current, long now_ms)
        {
            Invariant.require(binding.operation == null, "No overlapping controller commit.");
            Invariant.require(current.Length == binding.joint_count,
                "Complete commit vector.");
            // The SDK owns the task and units. This is the only controller-write site.
            int count = current.Length;
            for (int index = 0; index < count; index++) current[index] = binding.expected[index];
            binding.current_operation_id = binding.controller_writes + 1;
            binding.record_station(TracePhase.CommitRequested, current);
            visual.begin(binding);
            binding.work.emitting = true;
            try { binding.operation = binding.mechanism.SetJointValuesAsync(current, true); }
            finally { binding.work.emitting = false; }
            Invariant.require(binding.operation != null, "SDK returned a commit task.");
            binding.operation_started_ms = now_ms;
            binding.input_version = interaction.version;
            binding.status = "Updating virtual controller.";
            changed = true;
        }

        private void repair_station(Binding binding, double[] current)
        {
            Invariant.require(binding.operation == null, "Station repair follows commit.");
            Invariant.require(binding.graph.sealed_graph, "Station repair graph validated.");
            if (!requires_write(binding, current)) return;
            for (int index = 0; index < binding.graph.count; index++)
            {
                int follower = binding.graph.links[index].follower_index;
                if (!LinkGraph.finite(binding.lower[follower])
                    || !LinkGraph.finite(binding.upper[follower])
                    || binding.expected[follower] < binding.lower[follower]
                    || binding.expected[follower] > binding.upper[follower])
                    throw new InvalidOperationException("Station repair outside current limits.");
                current[follower] = binding.expected[follower];
            }
            apply_station_values(binding, current, TracePhase.StationRepairRequested);
            binding.station_repairs = Math.Min(binding.station_repairs + 1, 1000000000);
            changed = true;
        }

        private static void apply_station_values(Binding binding, double[] current,
            TracePhase phase)
        {
            Invariant.require(current.Length == binding.joint_count,
                "Complete station-only vector.");
            Invariant.require(!binding.work.emitting, "Station write is not recursive.");
            binding.record_station(phase, current);
            binding.work.emitting = true;
            try
            {
                if (!binding.mechanism.SetJointValues(current, false))
                {
                    throw new InvalidOperationException("Station-only joint repair rejected.");
                }
            }
            finally { binding.work.emitting = false; }
        }

        internal void cancel_visual_batch()
        {
            Invariant.require(clock.IsRunning, "Render cancellation belongs to active runtime.");
            Invariant.require(discovery != null, "Render cancellation has runtime owner.");
            visual.end();
        }

        private static bool requires_write(Binding binding, double[] current)
        {
            Invariant.require(binding.graph.sealed_graph, "Graph sealed before comparison.");
            Invariant.require(current.Length == binding.joint_count,
                "Complete vector.");
            for (int index = 0; index < binding.graph.count; index++)
            {
                int follower = binding.graph.links[index].follower_index;
                double tolerance = tolerance_si(binding.joint_types[follower]);
                if (Math.Abs(current[follower] - binding.expected[follower]) > tolerance)
                {
                    return true;
                }
            }
            return false;
        }

        private static bool controller_masters_match(Binding binding, double[] current,
            JointTarget position)
        {
            Invariant.require(binding.graph.sealed_graph, "Master readback graph validated.");
            Invariant.require(current.Length == binding.joint_count,
                "Master readback uses complete station snapshot.");
            for (int index = 0; index < binding.graph.count; index++)
            {
                int master = binding.graph.links[index].master_index;
                if (binding.graph.is_follower(master)) continue;
                bool prismatic = binding.joint_types[master] == JointType.Prismatic;
                double expected_value = LinkGraph.to_controller(current[master], prismatic);
                double actual_value = binding.read_axis(position, master);
                if (!LinkGraph.finite(actual_value)) return false;
                double tolerance = LinkGraph.to_controller(binding.tolerance[master], prismatic);
                if (Math.Abs(actual_value - expected_value) > tolerance) return false;
            }
            return true;
        }

        private static bool followers_match(Binding binding, JointTarget position)
        {
            Invariant.require(binding.graph.sealed_graph, "Follower readback graph validated.");
            Invariant.require(binding.readback_unit != null, "Follower readback unit available.");
            bool matches = true;
            for (int index = 0; index < binding.graph.count; index++)
            {
                int follower = binding.graph.links[index].follower_index;
                bool prismatic = binding.joint_types[follower] == JointType.Prismatic;
                double expected_value = LinkGraph.to_controller(
                    binding.expected[follower], prismatic);
                double actual_value = binding.read_axis(position, follower);
                double actual_master = binding.read_axis(position,
                    binding.graph.links[index].master_index);
                double units_to_si = prismatic ? 0.001 : Math.PI / 180.0;
                binding.record_pair(TracePhase.ControllerReadback, index,
                    actual_master * units_to_si, actual_value * units_to_si);
                binding.readback[follower] = actual_value;
                double tolerance = LinkGraph.to_controller(binding.tolerance[follower], prismatic);
                if (!LinkGraph.finite(actual_value)) matches = false;
                if (Math.Abs(actual_value - expected_value) > tolerance) matches = false;
            }
            binding.readback_observed = true;
            return matches;
        }

        private void drain_operations(long now_ms)
        {
            Invariant.require(now_ms >= 0, "Monotonic timestamp nonnegative.");
            Invariant.require(discovery.binding_count <= Limits.bindings_max, "Binding bound.");
            for (int index = 0; index < discovery.binding_count; index++)
            {
                Binding binding = discovery.bindings[index];
                if (binding.operation == null) continue;
                if (!binding.operation.IsCompleted)
                {
                    if (now_ms - binding.operation_started_ms > Limits.operation_timeout_ms)
                    {
                        if (!binding.failed)
                        {
                            quarantined = true;
                            fail(binding, "SDK write timed out; no further writes will start.");
                        }
                    }
                    continue;
                }
                try
                {
                    bool accepted = binding.operation.GetAwaiter().GetResult();
                    if (!accepted)
                    {
                        throw new InvalidOperationException("SDK rejected joint values.");
                    }
                    binding.controller_writes = Math.Min(binding.controller_writes + 1, 1000000000);
                    binding.record_station(TracePhase.CommitCompleted, binding.expected);
                    if (!binding.failed) begin_verification(binding, now_ms);
                }
                catch (Exception error)
                {
                    fail(binding, "Controller commit failed: " + error.Message);
                }
                finally { binding.operation = null; }
            }
        }

        private void begin_verification(Binding binding, long now_ms)
        {
            Invariant.require(binding.readback_unit != null, "Readback resolved before verify.");
            Invariant.require(!binding.verifying, "One readback sequence per binding.");
            binding.verifying = true;
            binding.verify_deadline_ms = now_ms + Limits.verify_timeout_ms;
            binding.readback_next_ms = now_ms;
            binding.status = "Awaiting controller readback.";
            changed = true;
        }

        private void verify(Binding binding, long now_ms)
        {
            Invariant.require(binding.verifying, "Verification explicitly started.");
            Invariant.require(binding.operation == null, "Commit completes before readback.");
            if (now_ms < binding.readback_next_ms) return;
            binding.readback_next_ms = now_ms + 100;
            // A newer drag supersedes the captured target, not the controller's write capability.
            double[] current = binding.current_values();
            if (binding.graph.roots_changed(current, binding.expected,
                binding.tolerance, current.Length))
            {
                binding.verifying = false;
                if (visual.owner == binding) visual.end();
                binding.work.signal();
                return;
            }
            JointTarget position = binding.readback_unit.GetPosition();
            if (followers_match(binding, position))
            {
                repair_station(binding, current);
                if (visual.owner == binding) visual.end();
                binding.verifying = false;
                binding.validated = true;
                binding.verified_count = Math.Min(binding.verified_count + 1, 1000000000);
                binding.status = "Controller readback verified.";
                changed = true;
                return;
            }
            if (now_ms >= binding.verify_deadline_ms)
            {
                fail(binding, "Follower controller readback did not match the requested position.");
            }
        }

        internal void fail(Binding binding, string message)
        {
            Invariant.require(binding != null, "Failed binding supplied.");
            Invariant.require(message != null, "Operational failure has a reason.");
            binding.failed = true;
            if (visual.owner == binding) visual.end();
            binding.verifying = false;
            binding.status = message;
            report(binding.mechanism.Name + ": " + message);
            changed = true;
        }

        internal static double tolerance_si(JointType type)
        {
            Invariant.require(type != JointType.Undefined, "Joint units defined.");
            Invariant.require(Limits.tolerance_linear_m > 0.0, "Positive linear tolerance.");
            return type == JointType.Prismatic ? Limits.tolerance_linear_m
                : Limits.tolerance_angular_rad;
        }

        internal void active_project_changed(object sender, EventArgs arguments)
        {
            Invariant.require(discovery != null, "Discovery initialized before subscription.");
            Invariant.require(clock.IsRunning, "Runtime clock active.");
            refresh_requested = true;
        }
    }
}
