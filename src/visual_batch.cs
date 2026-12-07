using ABB.Robotics.RobotStudio.Stations.Forms;

namespace LinkedMotorSync
{
    internal sealed class VisualBatch
    {
        internal Binding owner;
        private GraphicControl graphic;
        private bool previous_suspend;

        internal void begin(Binding binding)
        {
            Invariant.require(binding != null, "Render transaction owner supplied.");
            Invariant.require(owner == null, "One render transaction at a time.");
            owner = binding;
            graphic = GraphicControl.ActiveGraphicControl;
            if (graphic == null) return;
            if (graphic.IsDisposed)
            {
                graphic = null;
                return;
            }
            previous_suspend = graphic.SuspendRedraw;
            graphic.SuspendRedraw = true;
        }

        internal void end()
        {
            if (owner == null)
            {
                Invariant.require(graphic == null, "No graphic retained without a render owner.");
                return;
            }
            try
            {
                if (graphic == null) return;
                if (graphic.IsDisposed) return;
                graphic.SuspendRedraw = previous_suspend;
            }
            finally
            {
                graphic = null;
                owner = null;
                Invariant.require(owner == null, "Render ownership released after cleanup.");
            }
        }
    }
}
