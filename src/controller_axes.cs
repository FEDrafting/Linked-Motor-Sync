using System;
using System.Globalization;
using ABB.Robotics.Controllers;
using ABB.Robotics.Controllers.ConfigurationDomain;

namespace LinkedMotorSync
{
    internal sealed class ControllerAxes
    {
        private Instance[] units;
        private Instance[] robots;

        internal void reset()
        {
            units = null;
            robots = null;
            Invariant.require(units == null, "Unit configuration released with the controller.");
            Invariant.require(robots == null, "Robot configuration released with the controller.");
        }

        internal int locked_index(Controller controller, Instance[] joints, string unit_name,
            int[] logical, string joint_name)
        {
            Invariant.require(controller.IsVirtual, "Only virtual configuration is inspected.");
            Invariant.require(joints.Length <= Limits.config_joints_max, "Joint lookup bounded.");
            if (logical.Length > 6) return -1;
            Instance robot = robot_definition(controller, unit_name);
            if (robot == null) return -1;
            int found = -1;
            for (int index = 0; index < logical.Length; index++)
            {
                string member = text(robot, "use_joint_" + index);
                if (!string.Equals(member, joint_name, StringComparison.Ordinal)) continue;
                if (found >= 0) throw new NotSupportedException(
                    "Duplicate robot joint membership.");
                found = index;
            }
            if (found < 0) return -1;
            if (logical[found] != -1) return -1;
            // Match the visible axes before using configuration to identify a locked slot.
            for (int index = 0; index < logical.Length; index++)
            {
                if (logical[index] < 1) continue;
                Instance member = named(joints, text(robot, "use_joint_" + index));
                if (member == null || Convert.ToInt32(member.GetAttribute("logical_axis"),
                    CultureInfo.InvariantCulture) != logical[index])
                    throw new NotSupportedException(
                        "Controller joint order conflicts with station mapping for " + unit_name);
            }
            return found;
        }

        private Instance robot_definition(Controller controller, string unit_name)
        {
            Invariant.require(controller != null, "Configuration connection supplied.");
            Invariant.require(unit_name != null, "Station unit name supplied.");
            if (units == null) units = table(controller, "MECHANICAL_UNIT");
            Instance unit = named(units, unit_name);
            if (unit == null) return null;
            string robot_name = text(unit, "use_robot");
            if (string.IsNullOrWhiteSpace(robot_name)) return null;
            if (robots == null) robots = table(controller, "ROBOT");
            return named(robots, robot_name);
        }

        private static Instance[] table(Controller controller, string type)
        {
            Invariant.require(controller != null, "Configuration connection supplied.");
            Invariant.require(type != null, "Configuration type supplied.");
            Instance[] result = controller.Configuration.MotionControl[type].GetInstances();
            if (result.Length > Limits.config_joints_max)
                throw new NotSupportedException("Controller membership table exceeds 128 entries.");
            return result;
        }

        private static Instance named(Instance[] definitions, string name)
        {
            Invariant.require(definitions != null, "Configuration table supplied.");
            Invariant.require(definitions.Length <= Limits.config_joints_max, "Lookup bounded.");
            for (int index = 0; index < definitions.Length; index++)
            {
                if (string.Equals(definitions[index].Name, name, StringComparison.Ordinal))
                    return definitions[index];
            }
            return null;
        }

        private static string text(Instance definition, string attribute)
        {
            Invariant.require(definition != null, "Configuration instance supplied.");
            Invariant.require(attribute != null, "Configuration attribute supplied.");
            return Convert.ToString(definition.GetAttribute(attribute),
                CultureInfo.InvariantCulture);
        }
    }
}
