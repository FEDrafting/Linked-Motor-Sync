using System;
using System.Globalization;
using System.Diagnostics;
using ABB.Robotics.Controllers;
using ABB.Robotics.Controllers.ConfigurationDomain;
using ABB.Robotics.Controllers.MotionDomain;
using ABB.Robotics.RobotStudio.Stations;

namespace LinkedMotorSync
{
    internal sealed class Discovery
    {
        internal readonly ControllerSlot[] slots = new ControllerSlot[Limits.controllers_max];
        internal readonly Binding[] bindings = new Binding[Limits.bindings_max];
        internal int slot_count;
        internal int binding_count;
        private readonly Action<string> report;
        private readonly InteractionGate interaction;
        private readonly Stopwatch clock;
        private readonly PositionTrace trace;
        private readonly Action queue_preview;
        private readonly string[] joint_names = new string[Limits.config_joints_max];

        internal Discovery(Action<string> report, InteractionGate interaction, Stopwatch clock,
            PositionTrace trace, Action queue_preview)
        {
            Invariant.require(report != null, "Diagnostic sink supplied.");
            Invariant.require(interaction != null, "Input gate supplied.");
            Invariant.require(clock != null, "Monotonic clock supplied.");
            Invariant.require(trace != null, "Trace storage supplied.");
            Invariant.require(queue_preview != null, "Preview dispatcher supplied.");
            this.report = report;
            this.interaction = interaction;
            this.clock = clock;
            this.trace = trace;
            this.queue_preview = queue_preview;
            for (int index = 0; index < slots.Length; index++) slots[index] = new ControllerSlot();
            for (int index = 0; index < bindings.Length; index++) bindings[index] = new Binding();
        }

        internal void scan(Station station)
        {
            Invariant.require(slot_count == 0, "Previous controllers released before scan.");
            Invariant.require(binding_count == 0, "Previous bindings released before scan.");
            if (station == null) return;
            if (station.Irc5Controllers.Count > Limits.controllers_max)
            {
                report("Station exceeds eight virtual controllers; synchronization suspended.");
                return;
            }
            for (int index = 0; index < station.Irc5Controllers.Count; index++)
            {
                RsIrc5Controller reference = station.Irc5Controllers[index];
                ControllerSlot slot = slots[slot_count++];
                slot.station_controller = reference;
                slot.system_state = reference.SystemState;
                if (slot.system_state != SystemState.Started) continue;
                try { scan_controller(slot); }
                catch (Exception error)
                {
                    slot.failed = true;
                    report(reference.Name + ": discovery failed: " + error.Message);
                }
            }
            seal_bindings();
        }

        private void scan_controller(ControllerSlot slot)
        {
            Invariant.require(slot.controller == null, "Controller slot initially empty.");
            Invariant.require(slot.station_controller != null, "Station VC supplied.");
            // RsIrc5Controller identifies an in-station VC; no network discovery is performed.
            Guid system_id = Guid.Parse(slot.station_controller.SystemId);
            slot.controller = Controller.Connect(system_id, ConnectionType.RobotStudio, false);
            slot.connected = slot.controller.Connected;
            if (!slot.controller.IsVirtual)
            {
                throw new NotSupportedException("Virtual controllers only.");
            }
            if (!slot.controller.Connected)
            {
                throw new InvalidOperationException("Controller disconnected.");
            }
            slot.start_time = slot.controller.StartTime;
            slot.mapping_stamp = mapping_fingerprint(slot.station_controller);
            slot.failed = false;
            slot.units = slot.controller.MotionSystem.MechanicalUnits;
            if (slot.units.Count > Limits.units_max)
            {
                throw new NotSupportedException("Too many units.");
            }
            Instance[] joints = slot.controller.Configuration.MotionControl["JOINT"].GetInstances();
            if (joints.Length > Limits.config_joints_max)
            {
                throw new NotSupportedException("Motion configuration exceeds 128 joints.");
            }
            slot.joint_definitions = joints;
            for (int index = 0; index < joints.Length; index++)
            {
                joint_names[index] = joints[index].Name;
            }
            for (int index = 0; index < joints.Length; index++)
            {
                string master_name = attribute_text(joints[index], "follower_to_joint");
                if (string.IsNullOrWhiteSpace(master_name)) continue;
                int master_index = AxisMap.named_joint_index(
                    joint_names, joints.Length, master_name);
                Instance master = master_index < 0 ? null : joints[master_index];
                if (master == null)
                {
                    report(joints[index].Name + ": linked master not found: " + master_name);
                    continue;
                }
                try { add_link(slot, master, joints[index]); }
                catch (Exception error)
                {
                    // A bad link is explicit in the report; other mechanisms can still work.
                    report(master_name + " -> " + joints[index].Name + ": " + error.Message);
                }
            }
        }

        private void add_link(ControllerSlot slot, Instance master, Instance follower)
        {
            Invariant.require(slot.controller.IsVirtual, "Discovery only on virtual controllers.");
            Invariant.require(master != null, "Master configuration exists.");
            Invariant.require(follower != null, "Follower configuration exists.");
            Mechanism master_mechanism;
            Mechanism follower_mechanism;
            int master_index;
            int follower_index;
            resolve_axis(slot, master, out master_mechanism, out master_index);
            resolve_axis(slot, follower, out follower_mechanism, out follower_index);
            if (master_mechanism != follower_mechanism)
            {
                throw new NotSupportedException("Cross-mechanism links are unsupported.");
            }
            Binding binding = get_binding(slot, master_mechanism);
            if (binding.joint_types[master_index] != binding.joint_types[follower_index])
            {
                binding.failed = true;
                throw new NotSupportedException("Master and follower joint types differ.");
            }
            if (binding.joint_types[master_index] == JointType.Undefined)
            {
                binding.failed = true;
                throw new NotSupportedException("Undefined joint type.");
            }
            if (binding.graph.count == Limits.links_max)
            {
                binding.failed = true;
                throw new NotSupportedException("Mechanism exceeds 32 linked pairs.");
            }
            int pair_index = binding.graph.count;
            binding.graph.add(master_index, follower_index);
            binding.master_names[pair_index] = master.Name;
            binding.follower_names[pair_index] = follower.Name;
        }

        private Binding get_binding(ControllerSlot slot, Mechanism mechanism)
        {
            Invariant.require(slot != null, "Controller owner supplied.");
            Invariant.require(mechanism != null, "Mapped mechanism supplied.");
            if (mechanism.MultiAxisRobot)
            {
                throw new NotSupportedException("MultiAxisRobot split-unit mapping unsupported.");
            }
            for (int index = 0; index < binding_count; index++)
            {
                if (bindings[index].mechanism != mechanism) continue;
                if (bindings[index].slot != slot)
                {
                    bindings[index].failed = true;
                    throw new NotSupportedException("Mechanism shared across controllers.");
                }
                return bindings[index];
            }
            if (binding_count == Limits.bindings_max)
            {
                throw new NotSupportedException("Station exceeds 32 linked mechanisms.");
            }
            Binding binding = bindings[binding_count++];
            binding.slot = slot;
            binding.interaction = interaction;
            binding.clock = clock;
            binding.trace = trace;
            binding.queue_preview = queue_preview;
            binding.input_version = interaction.version;
            binding.mechanism = mechanism;
            try { binding.capture_definition(); }
            catch (Exception) { binding.failed = true; throw; }
            int count = binding.joint_count;
            for (int index = 0; index < count; index++)
            {
                binding.tolerance[index] = binding.joint_types[index] == JointType.Prismatic
                    ? Limits.tolerance_linear_m : Limits.tolerance_angular_rad;
            }
            return binding;
        }

        private void resolve_axis(ControllerSlot slot, Instance joint,
            out Mechanism mechanism, out int joint_index)
        {
            Invariant.require(slot.station_controller != null, "Station mapping exists.");
            Invariant.require(slot.controller.IsVirtual, "Virtual controller mapping.");
            int logical_axis = Convert.ToInt32(joint.GetAttribute("logical_axis"),
                CultureInfo.InvariantCulture);
            if (logical_axis < 1) throw new NotSupportedException("Invalid logical axis.");
            mechanism = null;
            joint_index = -1;
            RsMechanicalUnitCollection units = slot.station_controller.MechanicalUnits;
            if (units.Count > Limits.units_max)
            {
                throw new NotSupportedException("Too many mappings.");
            }
            for (int index = 0; index < units.Count; index++)
            {
                RsMechanicalUnit unit = units[index];
                if (unit.Mechanism == null) continue;
                int[] logical = unit.GetLogicalAxis();
                int[] mapping = unit.GetMechanismJointIndex();
                if (logical.Length > Limits.joints_max) continue;
                if (logical.Length != mapping.Length) continue;
                for (int axis = 0; axis < logical.Length; axis++)
                {
                    if (logical[axis] != logical_axis) continue;
                    int active_index = active_joint_index(unit.Mechanism, mapping[axis]);
                    accept_axis(unit.Mechanism, active_index, ref mechanism, ref joint_index);
                }
            }
            if (mechanism == null)
                resolve_locked_axis(slot, joint.Name, ref mechanism, ref joint_index);
            if (mechanism == null) throw new NotSupportedException(
                "Logical axis " + logical_axis + " (" + joint.Name + ") is not mapped.");
        }

        private static void resolve_locked_axis(ControllerSlot slot, string joint_name,
            ref Mechanism mechanism, ref int joint_index)
        {
            Invariant.require(slot.joint_definitions != null, "Joint configuration captured.");
            Invariant.require(slot.controller.IsVirtual, "Locked mapping on virtual controllers.");
            RsMechanicalUnitCollection units = slot.station_controller.MechanicalUnits;
            if (units.Count > Limits.units_max)
                throw new NotSupportedException("Too many mappings.");
            for (int index = 0; index < units.Count; index++)
            {
                RsMechanicalUnit unit = units[index];
                if (unit.Mechanism == null) continue;
                int[] logical = unit.GetLogicalAxis();
                int[] mapping = unit.GetMechanismJointIndex();
                if (logical.Length != mapping.Length) continue;
                if (logical.Length > 6 || Array.IndexOf(logical, -1) < 0) continue;
                int axis = slot.axes.locked_index(slot.controller, slot.joint_definitions,
                    unit.Name, logical, joint_name);
                if (axis < 0) continue;
                int active = active_joint_index(unit.Mechanism, mapping[axis]);
                accept_axis(unit.Mechanism, active, ref mechanism, ref joint_index);
            }
        }

        private static void accept_axis(Mechanism candidate, int candidate_index,
            ref Mechanism mechanism, ref int joint_index)
        {
            Invariant.require(candidate != null, "Candidate mapping has a mechanism.");
            Invariant.require(candidate_index >= 0, "Candidate mapping has an active joint.");
            if (mechanism != null)
            {
                if (mechanism != candidate) throw new NotSupportedException(
                    "Ambiguous logical axis mapping.");
                if (joint_index != candidate_index) throw new NotSupportedException(
                    "Ambiguous mechanism joint mapping.");
            }
            mechanism = candidate;
            joint_index = candidate_index;
        }

        internal static int active_joint_index(Mechanism mechanism, int raw_index)
        {
            Invariant.require(mechanism != null, "Mechanism supplied.");
            Invariant.require(Limits.joints_max > 0, "Joint capacity positive.");
            int count = mechanism.NumActiveJoints;
            if (count > Limits.joints_max) throw new NotSupportedException("More than 12 joints.");
            int[] active = mechanism.GetActiveJoints();
            if (active.Length != count)
            {
                throw new NotSupportedException("Invalid active joint mask.");
            }
            int active_index = AxisMap.active_index(active, raw_index);
            if (active_index >= 0) return active_index;
            throw new NotSupportedException("Joint is outside the active mechanism vector.");
        }

        internal static ulong mapping_fingerprint(RsIrc5Controller reference)
        {
            Invariant.require(reference != null, "Station reference supplied.");
            Invariant.require(Limits.units_max > 0, "Mapping capacity positive.");
            RsMechanicalUnitCollection units = reference.MechanicalUnits;
            if (units.Count > Limits.units_max)
            {
                throw new NotSupportedException("Too many mappings.");
            }
            ulong stamp = 14695981039346656037UL;
            for (int index = 0; index < units.Count; index++)
            {
                RsMechanicalUnit unit = units[index];
                stamp = stamp_add(stamp, unit.Name.GetHashCode());
                if (unit.Mechanism == null) continue;
                stamp = stamp_add(stamp, unit.Mechanism.UniqueId.GetHashCode());
                int[] logical = unit.GetLogicalAxis();
                int[] mapping = unit.GetMechanismJointIndex();
                if (mapping.Length > Limits.joints_max) throw new NotSupportedException(
                    "Mapping exceeds 12 joints.");
                if (logical.Length != mapping.Length) throw new NotSupportedException(
                    "Logical and mechanism mapping lengths differ.");
                for (int axis = 0; axis < mapping.Length; axis++)
                {
                    stamp = stamp_add(stamp, mapping[axis]);
                    stamp = stamp_add(stamp, logical[axis]);
                }
            }
            return stamp;
        }

        private static ulong stamp_add(ulong stamp, int value)
        {
            return unchecked((stamp ^ (uint)value) * 1099511628211UL);
        }

        private void seal_bindings()
        {
            Invariant.require(binding_count <= bindings.Length, "Binding count bounded.");
            Invariant.require(slot_count <= slots.Length, "Controller count bounded.");
            for (int index = 0; index < binding_count; index++)
            {
                Binding binding = bindings[index];
                try
                {
                    if (binding.failed)
                    {
                        throw new NotSupportedException("Invalid joint definition.");
                    }
                    if (!binding.graph.seal(binding.mechanism.NumActiveJoints))
                    {
                        throw new NotSupportedException("Invalid or cyclic follower graph.");
                    }
                    resolve_readback(binding);
                    binding.mechanism.JointValuesChanged += binding.joint_values_changed;
                    binding.work.signal();
                    binding.status = "Ready; controller write not yet verified.";
                }
                catch (Exception error)
                {
                    binding.failed = true;
                    binding.status = error.Message;
                    report(binding.mechanism.Name + ": " + error.Message);
                }
            }
        }

        private void resolve_readback(Binding binding)
        {
            Invariant.require(binding.graph.sealed_graph, "Graph resolved before readback.");
            Invariant.require(binding.slot.units != null, "PC SDK units available.");
            RsMechanicalUnitCollection mappings = binding.slot.station_controller.MechanicalUnits;
            for (int index = 0; index < mappings.Count; index++)
            {
                RsMechanicalUnit mapping = mappings[index];
                if (mapping.Mechanism != binding.mechanism) continue;
                int[] indices = mapping.GetMechanismJointIndex();
                if (indices.Length > 6) continue;
                if (!covers_links(binding, indices)) continue;
                for (int unit_index = 0; unit_index < binding.slot.units.Count; unit_index++)
                {
                    MechanicalUnit unit = binding.slot.units[unit_index];
                    if (!string.Equals(unit.Name, mapping.Name, StringComparison.Ordinal)) continue;
                    if (unit.NumberOfAxes != indices.Length) continue;
                    binding.readback_unit = unit;
                    binding.readback_mapping = mapping;
                    return;
                }
            }
            throw new NotSupportedException("No readback unit covers the linked joints.");
        }

        private static bool covers_links(Binding binding, int[] indices)
        {
            Invariant.require(binding != null, "Binding supplied.");
            Invariant.require(indices.Length <= 6, "Controller position vector bounded.");
            for (int index = 0; index < Limits.joints_max; index++)
            {
                binding.position_indices[index] = -1;
            }
            for (int index = 0; index < indices.Length; index++)
            {
                int active = active_joint_index(binding.mechanism, indices[index]);
                binding.position_indices[active] = index;
            }
            for (int index = 0; index < binding.graph.count; index++)
            {
                Link link = binding.graph.links[index];
                if (binding.position_indices[link.master_index] < 0) return false;
                if (binding.position_indices[link.follower_index] < 0) return false;
            }
            return true;
        }

        private static string attribute_text(Instance instance, string name)
        {
            Invariant.require(instance != null, "Configuration instance supplied.");
            Invariant.require(name != null, "Attribute name supplied.");
            return Convert.ToString(instance.GetAttribute(name), CultureInfo.InvariantCulture);
        }

        internal bool active_operation()
        {
            Invariant.require(binding_count <= Limits.bindings_max, "Binding count bounded.");
            Invariant.require(slot_count <= Limits.controllers_max, "Controller count bounded.");
            for (int index = 0; index < binding_count; index++)
            {
                if (bindings[index].operation != null) return true;
            }
            return false;
        }

        internal void release()
        {
            Invariant.require(!active_operation(), "Wait for SDK writes before releasing owners.");
            Invariant.require(slot_count <= Limits.controllers_max, "Controller count bounded.");
            for (int index = 0; index < binding_count; index++)
            {
                bindings[index].verifying = false;
                bindings[index].release();
            }
            for (int index = 0; index < slot_count; index++)
            {
                ControllerSlot slot = slots[index];
                if (slot.units != null)
                {
                    for (int unit_index = 0; unit_index < slot.units.Count; unit_index++)
                    {
                        slot.units[unit_index].Dispose();
                    }
                }
                if (slot.controller != null) slot.controller.Dispose();
                slot.controller = null;
                slot.units = null;
                slot.station_controller = null;
                slot.connected = false;
                slot.axes.reset();
                slot.joint_definitions = null;
                slot.system_state = default(SystemState);
            }
            slot_count = 0;
            binding_count = 0;
        }
    }
}
