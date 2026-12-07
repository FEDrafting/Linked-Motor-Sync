// Test-only SDK doubles. This executable has no ABB assemblies or controller connectivity.
using System;
using System.Collections.Generic;
using System.Threading.Tasks;

namespace System.Windows.Forms
{
    public enum MouseButtons { None, Left }
    public static class Control
    {
        public static MouseButtons MouseButtons { get; set; }
    }
}

namespace ABB.Robotics.Controllers.RapidDomain
{
    public enum ExecutionStatus { Stopped, Running }
    public sealed class Rapid
    {
        private ExecutionStatus status;
        public bool ThrowOnRead { get; set; }
        public ExecutionStatus ExecutionStatus
        {
            get
            {
                if (ThrowOnRead) throw new InvalidOperationException("Disconnected during event.");
                return status;
            }
            set { status = value; }
        }
    }
    public struct RobotAxes
    {
        public double Rax_1, Rax_2, Rax_3, Rax_4, Rax_5, Rax_6;
    }
    public struct ExternalAxes
    {
        public double Eax_a, Eax_b, Eax_c, Eax_d, Eax_e, Eax_f;
    }
    public struct JointTarget
    {
        public RobotAxes RobAx;
        public ExternalAxes ExtAx;
    }
}

namespace ABB.Robotics.Controllers.ConfigurationDomain
{
    public sealed class Instance
    {
        public string Name { get; set; }
        public readonly Dictionary<string, object> Attributes = new Dictionary<string, object>();
        public object GetAttribute(string name) { return Attributes[name]; }
    }
    public sealed class ConfigurationType
    {
        public Instance[] Instances { get; set; }
        public Instance[] GetInstances() { return Instances; }
    }
    public sealed class Configuration
    {
        public readonly Dictionary<string, ConfigurationType> MotionControl =
            new Dictionary<string, ConfigurationType>();
    }
}

namespace ABB.Robotics.Controllers.MotionDomain
{
    using ABB.Robotics.Controllers.RapidDomain;
    public enum MechanicalUnitType { Other, TcpRobot }
    public sealed class MechanicalUnit : IDisposable
    {
        public string Name { get; set; }
        public int NumberOfAxes { get; set; }
        public MechanicalUnitType Type { get; set; }
        public JointTarget Position;
        public int PositionReads { get; set; }
        public int DisposeCount { get; set; }
        public JointTarget GetPosition() { PositionReads++; return Position; }
        public void Dispose() { DisposeCount++; }
    }
    public sealed class MechanicalUnitCollection : List<MechanicalUnit> { }
    public sealed class MotionSystem
    {
        public readonly MechanicalUnitCollection MechanicalUnits = new MechanicalUnitCollection();
    }
}

namespace ABB.Robotics.Controllers
{
    using ABB.Robotics.Controllers.ConfigurationDomain;
    using ABB.Robotics.Controllers.MotionDomain;
    using ABB.Robotics.Controllers.RapidDomain;
    public enum ConnectionType { RobotStudio }
    public sealed class Controller : IDisposable
    {
        public static readonly Dictionary<Guid, Controller> Registry = new Dictionary<Guid, Controller>();
        public bool IsVirtual { get; set; }
        public bool Connected { get; set; }
        public DateTime StartTime { get; set; }
        public int ConnectCount { get; set; }
        public int DisposeCount { get; set; }
        public readonly Rapid Rapid = new Rapid();
        public readonly MotionSystem MotionSystem = new MotionSystem();
        public readonly Configuration Configuration = new Configuration();
        public static Controller Connect(Guid id, ConnectionType type, bool option)
        {
            Controller value = Registry[id];
            value.ConnectCount++;
            return value;
        }
        public void Dispose() { DisposeCount++; }
    }
}

namespace ABB.Robotics.RobotStudio
{
    using ABB.Robotics.RobotStudio.Stations;
    public static class Simulator
    {
        public static SimulationState State { get; set; }
    }
}

namespace ABB.Robotics.RobotStudio.Stations
{
    using ABB.Robotics.Controllers.MotionDomain;
    using ABB.Robotics.Controllers.RapidDomain;
    public enum SystemState { Stopped, Started }
    public enum SimulationState { Stopped, Ready, Running, Paused }
    public enum JointType { Undefined, Prismatic, Revolute }
    public sealed class Station
    {
        public static Station ActiveStation { get; set; }
        public static bool IsLoading { get; set; }
        public readonly List<RsIrc5Controller> Irc5Controllers = new List<RsIrc5Controller>();
    }
    public sealed class RsIrc5Controller
    {
        public string Name { get; set; }
        public string SystemId { get; set; }
        public SystemState SystemState { get; set; }
        public readonly RsMechanicalUnitCollection MechanicalUnits = new RsMechanicalUnitCollection();
    }
    public sealed class RsMechanicalUnitCollection : List<RsMechanicalUnit> { }
    public sealed class RsMechanicalUnit
    {
        public string Name { get; set; }
        public Mechanism Mechanism { get; set; }
        public int[] Logical { get; set; }
        public int[] Indices { get; set; }
        public int[] GetLogicalAxis() { return (int[])Logical.Clone(); }
        public int[] GetMechanismJointIndex() { return (int[])Indices.Clone(); }
    }
    public sealed class Mechanism
    {
        public string Name { get; set; }
        public Guid UniqueId { get; set; }
        public bool MultiAxisRobot { get; set; }
        public int[] Active { get; set; }
        public JointType[] Types { get; set; }
        public double[] Lower { get; set; }
        public double[] Upper { get; set; }
        public double[] Values { get; set; }
        public MechanicalUnit Unit { get; set; }
        public bool CommitUpdatesController { get; set; }
        public double EvaluatedLimitShift { get; set; }
        public Task<bool> PendingCommit { get; set; }
        public int ControllerWrites { get; set; }
        public int StationWrites { get; set; }
        public int NumActiveJoints { get { return Active.Length; } }
        public event EventHandler JointValuesChanged;
        public int[] GetActiveJoints() { return (int[])Active.Clone(); }
        public JointType[] GetJointTypes() { return (JointType[])Types.Clone(); }
        public double[] GetJointValues() { return (double[])Values.Clone(); }
        public void GetJointLimits(out double[] lower, out double[] upper)
        {
            GetStaticJointLimits(out lower, out upper);
            if (upper.Length > 0) upper[upper.Length - 1] += EvaluatedLimitShift;
        }
        public void GetStaticJointLimits(out double[] lower, out double[] upper)
        {
            lower = (double[])Lower.Clone();
            upper = (double[])Upper.Clone();
        }
        public void Notify()
        {
            if (JointValuesChanged != null) JointValuesChanged(this, EventArgs.Empty);
        }
        public bool SetJointValues(double[] values, bool updateController)
        {
            StationWrites++;
            Values = (double[])values.Clone();
            Notify();
            return true;
        }
        public Task<bool> SetJointValuesAsync(double[] values, bool updateController)
        {
            if (!updateController) throw new InvalidOperationException("Expected VC update.");
            ControllerWrites++;
            SetJointValues(values, false);
            if (CommitUpdatesController)
            {
                JointTarget position = new JointTarget();
                position.ExtAx.Eax_a = values[0] * 1000;
                position.ExtAx.Eax_b = values[1] * 1000;
                position.ExtAx.Eax_c = values[2] * 1000;
                position.ExtAx.Eax_d = values[3] * 1000;
                Unit.Position = position;
            }
            return PendingCommit ?? Task.FromResult(true);
        }
    }
}

namespace ABB.Robotics.RobotStudio.Stations.Forms
{
    public sealed class GraphicControl
    {
        public static GraphicControl ActiveGraphicControl { get; set; }
        public bool IsDisposed { get; set; }
        public bool SuspendRedraw { get; set; }
    }
}
