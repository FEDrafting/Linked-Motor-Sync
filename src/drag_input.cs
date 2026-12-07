using System;
using ABB.Robotics.RobotStudio.Stations.Forms;

namespace LinkedMotorSync
{
    internal sealed class DragInput
    {
        private readonly Synchronizer synchronizer;
        private GraphicControl graphic;

        internal DragInput(Synchronizer synchronizer)
        {
            Invariant.require(synchronizer != null, "Runtime supplies the input clock and gate.");
            Invariant.require(synchronizer.clock.IsRunning, "Monotonic input clock running.");
            this.synchronizer = synchronizer;
        }

        internal void start()
        {
            Invariant.require(graphic == null, "Input subscription starts detached.");
            Invariant.require(synchronizer != null, "Runtime owner exists.");
            GraphicControl.ActiveGraphicControlChanged += active_graphic_changed;
            attach();
        }

        private void active_graphic_changed(object sender, EventArgs arguments)
        {
            Invariant.require(synchronizer != null, "Input subscription has runtime owner.");
            Invariant.require(synchronizer.clock.IsRunning, "Input clock active.");
            detach();
            attach();
        }

        private void attach()
        {
            Invariant.require(graphic == null, "Previous graphic detached.");
            Invariant.require(synchronizer != null, "Input owner exists.");
            graphic = GraphicControl.ActiveGraphicControl;
            if (graphic == null) return;
            graphic.MouseDown += mouse_changed;
            graphic.MouseUp += mouse_changed;
            graphic.MouseCaptureChanged += capture_changed;
        }

        private void mouse_changed(object sender, System.Windows.Forms.MouseEventArgs arguments)
        {
            Invariant.require(sender == graphic, "Active graphics control owns mouse event.");
            Invariant.require(arguments != null, "Mouse event arguments supplied.");
            synchronizer.cancel_visual_batch();
            synchronizer.interaction.observe_mouse(synchronizer.clock.ElapsedMilliseconds);
        }

        private void capture_changed(object sender, EventArgs arguments)
        {
            Invariant.require(sender == graphic, "Active graphics control owns capture event.");
            Invariant.require(synchronizer.clock.IsRunning, "Input clock active.");
            synchronizer.cancel_visual_batch();
            synchronizer.interaction.observe_mouse(synchronizer.clock.ElapsedMilliseconds);
        }

        private void detach()
        {
            Invariant.require(synchronizer != null, "Input owner exists.");
            Invariant.require(synchronizer.clock.IsRunning, "Input clock active.");
            if (graphic == null) return;
            graphic.MouseDown -= mouse_changed;
            graphic.MouseUp -= mouse_changed;
            graphic.MouseCaptureChanged -= capture_changed;
            graphic = null;
        }

        internal void stop()
        {
            Invariant.require(synchronizer != null, "Input owner exists during shutdown.");
            Invariant.require(synchronizer.clock.IsRunning, "Shutdown clock active.");
            GraphicControl.ActiveGraphicControlChanged -= active_graphic_changed;
            detach();
        }
    }
}
