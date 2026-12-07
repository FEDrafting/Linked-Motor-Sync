using System;
using System.Diagnostics;
using System.Threading.Tasks;
using ABB.Robotics.Controllers;
using ABB.Robotics.Controllers.MotionDomain;
using ABB.Robotics.Controllers.RapidDomain;
using ABB.Robotics.RobotStudio;
using ABB.Robotics.RobotStudio.Stations;
using PCMechanicalUnitType = ABB.Robotics.Controllers.MotionDomain.MechanicalUnitType;

namespace LinkedMotorSync
{
    internal sealed class ControllerSlot
    {
        internal readonly ControllerAxes axes = new ControllerAxes();
        internal ABB.Robotics.Controllers.ConfigurationDomain.Instance[] joint_definitions;
        internal RsIrc5Controller station_controller;
        internal Controller controller;
        internal DateTime start_time;
        internal MechanicalUnitCollection units;
        internal ulong mapping_stamp;
        internal SystemState system_state;
        internal bool connected;
        internal bool failed;
    }

    internal sealed class Binding
    {
        internal readonly LinkGraph graph = new LinkGraph();
        internal readonly WorkSignal work = new WorkSignal();
        internal readonly WorkSignal preview_work = new WorkSignal();
        // Live previews must not overwrite a target whose controller commit is still pending.
        internal readonly double[] preview_target = new double[Limits.joints_max];
        internal readonly int[] position_indices = new int[Limits.joints_max];
        internal readonly string[] master_names = new string[Limits.links_max];
        internal readonly string[] follower_names = new string[Limits.links_max];
        internal readonly double[] expected = new double[Limits.joints_max];
        internal readonly double[] tolerance = new double[Limits.joints_max];
        internal readonly double[] readback = new double[Limits.joints_max];
        internal ControllerSlot slot;
        internal InteractionGate interaction;
        internal Stopwatch clock;
        internal PositionTrace trace;
        internal Action queue_preview;
        internal uint input_version;
        internal Mechanism mechanism;
        internal RsMechanicalUnit readback_mapping;
        internal MechanicalUnit readback_unit;
        internal JointType[] joint_types;
        internal double[] lower;
        internal double[] upper;
        internal int[] active_joints;
        internal int joint_count;
        internal bool definition_captured;
        private double[] definition_lower;
        private double[] definition_upper;
        internal Task<bool> operation;
        internal long operation_started_ms;
        internal long verify_deadline_ms;
        internal long readback_next_ms;
        internal bool suspended;
        internal bool failed;
        internal bool verifying;
        internal bool validated;
        internal int verified_count;
        internal int controller_writes;
        internal int station_repairs;
        internal int preview_updates;
        internal int current_operation_id;
        internal bool readback_observed;
        internal string input_error;
        internal string status = "Discovered; awaiting controller verification.";

        internal void joint_values_changed(object sender, EventArgs arguments)
        {
            // Capture diagnostics here; both kinds of writes belong to the owned UI dispatchers.
            Invariant.require(mechanism != null, "Subscribed mechanism exists.");
            Invariant.require(sender == mechanism, "Joint callback owns this mechanism.");
            try
            {
                double[] values = mechanism.GetJointValues();
                TracePhase phase = work.emitting ? TracePhase.StationOwnPreview
                    : TracePhase.StationExternal;
                record_station(phase, values);
                if (work.emitting) return;
                if (!accepts_input())
                {
                    work.reset();
                    preview_work.reset();
                    return;
                }
                interaction.observe_joint(clock.ElapsedMilliseconds);
                work.signal();
                preview_work.signal();
                queue_preview();
            }
            catch (Exception error) { input_error = error.Message; }
        }

        internal bool accepts_input()
        {
            Invariant.require(slot != null, "Subscribed binding has a controller owner.");
            Invariant.require(slot.controller != null, "Subscribed binding has a connection.");
            if (Station.IsLoading) return false;
            if (!slot.controller.Connected) return false;
            if (slot.station_controller.SystemState != SystemState.Started) return false;
            if (slot.controller.Rapid.ExecutionStatus != ExecutionStatus.Stopped) return false;
            SimulationState state = Simulator.State;
            return state == SimulationState.Stopped || state == SimulationState.Ready;
        }

        internal void capture_definition()
        {
            Invariant.require(mechanism != null, "Definition has a mechanism owner.");
            Invariant.require(!definition_captured, "Definition captured once per discovery.");
            joint_count = mechanism.NumActiveJoints;
            active_joints = mechanism.GetActiveJoints();
            joint_types = mechanism.GetJointTypes();
            mechanism.GetJointLimits(out lower, out upper);
            mechanism.GetStaticJointLimits(out definition_lower, out definition_upper);
            if (joint_count <= 0 || joint_count > Limits.joints_max
                || active_joints.Length != joint_count || joint_types.Length != joint_count
                || lower.Length != joint_count || upper.Length != joint_count
                || definition_lower.Length != joint_count || definition_upper.Length != joint_count)
            {
                throw new NotSupportedException(
                    "Invalid or unsupported mechanism joint definition.");
            }
            active_joints = (int[])active_joints.Clone();
            joint_types = (JointType[])joint_types.Clone();
            lower = (double[])lower.Clone();
            upper = (double[])upper.Clone();
            definition_lower = (double[])definition_lower.Clone();
            definition_upper = (double[])definition_upper.Clone();
            definition_captured = true;
        }

        internal bool definition_matches()
        {
            Invariant.require(definition_captured, "Definition snapshot exists before comparison.");
            Invariant.require(joint_count <= Limits.joints_max, "Definition comparison bounded.");
            if (mechanism.NumActiveJoints != joint_count) return false;
            int[] active = mechanism.GetActiveJoints();
            JointType[] types = mechanism.GetJointTypes();
            double[] minimum;
            double[] maximum;
            // Pose-dependent limits are not part of the mechanism's static definition.
            mechanism.GetStaticJointLimits(out minimum, out maximum);
            if (active.Length != joint_count || types.Length != joint_count
                || minimum.Length != joint_count || maximum.Length != joint_count) return false;
            for (int index = 0; index < joint_count; index++)
            {
                if (active[index] != active_joints[index]) return false;
                if (types[index] != joint_types[index]) return false;
                if (!minimum[index].Equals(definition_lower[index])) return false;
                if (!maximum[index].Equals(definition_upper[index])) return false;
            }
            return true;
        }

        internal double[] current_values()
        {
            Invariant.require(definition_captured, "Current values have a captured layout.");
            Invariant.require(graph.sealed_graph, "Current values belong to a validated graph.");
            if (!definition_matches()) throw new InvalidOperationException(
                "Mechanism joint definition changed; waiting for mapping refresh.");
            double[] values = mechanism.GetJointValues();
            if (values.Length != joint_count) throw new InvalidOperationException(
                "Mechanism joint vector differs from the captured definition.");
            mechanism.GetJointLimits(out lower, out upper);
            if (lower.Length != joint_count || upper.Length != joint_count)
                throw new InvalidOperationException("Mechanism returned an invalid limits vector.");
            return values;
        }

        internal void record_station(TracePhase phase, double[] values)
        {
            Invariant.require(trace != null, "Trace storage allocated before subscription.");
            Invariant.require(graph.count <= Limits.links_max, "Trace work bounded per event.");
            if (values.Length < joint_count) return;
            if (mechanism.NumActiveJoints != joint_count) return;
            for (int index = 0; index < graph.count; index++)
            {
                Link link = graph.links[index];
                record_pair(phase, index, values[link.master_index], values[link.follower_index]);
            }
        }

        internal void record_pair(TracePhase phase, int pair_index, double master_si,
            double follower_si)
        {
            Invariant.require(pair_index >= 0, "Trace pair index nonnegative.");
            Invariant.require(pair_index < graph.count, "Trace pair index within graph.");
            PositionSample sample = new PositionSample();
            sample.time_ms = clock.ElapsedMilliseconds;
            sample.phase = phase;
            sample.master_name = master_names[pair_index];
            sample.follower_name = follower_names[pair_index];
            sample.master_si = master_si;
            sample.follower_si = follower_si;
            sample.prismatic = joint_types[graph.links[pair_index].master_index]
                == JointType.Prismatic;
            sample.operation = current_operation_id;
            trace.record(ref sample);
        }

        internal bool take_dirty()
        {
            Invariant.require(graph.sealed_graph, "Only validated bindings are scheduled.");
            Invariant.require(operation == null, "One operation per binding.");
            return work.take();
        }

        internal void release()
        {
            Invariant.require(operation == null, "No outstanding write during release.");
            Invariant.require(!verifying, "No outstanding verification during release.");
            if (mechanism != null) mechanism.JointValuesChanged -= joint_values_changed;
            // ControllerSlot owns PC SDK units. Bindings only borrow them.
            mechanism = null;
            readback_unit = null;
            slot = null;
            graph.reset();
            definition_captured = false;
            joint_count = 0;
            work.reset();
            preview_work.reset();
            failed = false;
            suspended = false;
            validated = false;
            verified_count = 0;
            controller_writes = 0;
            station_repairs = 0;
            preview_updates = 0;
            current_operation_id = 0;
            readback_observed = false;
            input_error = null;
        }

        internal double read_axis(JointTarget position, int mechanism_index)
        {
            Invariant.require(readback_unit != null, "Readback unit resolved.");
            Invariant.require(mechanism_index >= 0, "Mechanism index nonnegative.");
            Invariant.require(mechanism_index < joint_count, "Joint index in captured layout.");
            // Controller position fields follow the mapped unit order, not logical-axis numbers.
            int index = position_indices[mechanism_index];
            Invariant.require(index >= 0, "Joint represented in readback unit.");
            if (readback_unit.Type == PCMechanicalUnitType.TcpRobot)
            {
                switch (index)
                {
                    case 0: return position.RobAx.Rax_1;
                    case 1: return position.RobAx.Rax_2;
                    case 2: return position.RobAx.Rax_3;
                    case 3: return position.RobAx.Rax_4;
                    case 4: return position.RobAx.Rax_5;
                    case 5: return position.RobAx.Rax_6;
                    default: throw new NotSupportedException("Robot readback exceeds six axes.");
                }
            }
            switch (index)
            {
                case 0: return position.ExtAx.Eax_a;
                case 1: return position.ExtAx.Eax_b;
                case 2: return position.ExtAx.Eax_c;
                case 3: return position.ExtAx.Eax_d;
                case 4: return position.ExtAx.Eax_e;
                case 5: return position.ExtAx.Eax_f;
                default: throw new NotSupportedException("External readback exceeds six axes.");
            }
        }
    }
}
