using System;
using System.Drawing;
using System.Windows.Forms;

namespace LinkedMotorSync
{
    internal sealed class StatusView : UserControl
    {
        internal readonly TextBox text = new TextBox();
        internal readonly Button refresh = new Button();
        internal readonly Button toggle = new Button();

        internal StatusView()
        {
            Invariant.require(text != null, "Status control allocated at startup.");
            Invariant.require(refresh != null, "Refresh control allocated at startup.");
            Size = new Size(430, 580);
            Dock = DockStyle.Fill;
            text.Multiline = true;
            text.ReadOnly = true;
            text.ScrollBars = ScrollBars.Both;
            text.WordWrap = false;
            text.Dock = DockStyle.Fill;
            text.Font = new Font(FontFamily.GenericMonospace, 9.0f);
            FlowLayoutPanel buttons = new FlowLayoutPanel();
            buttons.Dock = DockStyle.Bottom;
            buttons.Height = 72;
            refresh.Text = "Refresh mappings";
            refresh.AutoSize = true;
            refresh.Enabled = true;
            toggle.Text = "Disable synchronization";
            toggle.AutoSize = true;
            toggle.Enabled = true;
            buttons.Controls.Add(refresh);
            buttons.Controls.Add(toggle);
            Controls.Add(text);
            Controls.Add(buttons);
        }
    }
}
