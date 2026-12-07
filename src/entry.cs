using System;
using System.Globalization;
using System.IO;
using System.Text;
using System.Windows.Forms;
using Interlocked = System.Threading.Interlocked;
using ABB.Robotics.RobotStudio;
using ABB.Robotics.RobotStudio.Environment;
using ABB.Robotics.RobotStudio.Stations;

namespace LinkedMotorSync
{
    public static class Entry
    {
        private const int messages_max = 32;
        private const int report_chars_max = 65536;
        private static readonly string[] messages = new string[messages_max];
        private static readonly StringBuilder snapshot = new StringBuilder(report_chars_max);
        private static readonly Timer timer = new Timer();
        private static readonly StatusView view = new StatusView();
        private static readonly Synchronizer synchronizer = new Synchronizer(report);
        private static readonly DragInput drag_input = new DragInput(synchronizer);
        private static readonly CommandBarButton panel_button = new CommandBarButton(
            "LinkedMotorSync.Panel", "Linked Motor Sync");
        private static readonly ToolWindow panel = new ToolWindow(
            "LinkedMotorSync.StatusPanel", view, "Linked Motor Sync");
        private static int messages_count;
        private static int message_next;
        private static long snapshot_next_ms;
        private static bool initialized;
        private static bool exiting;
        private static string status_path;
        private static string trace_path;
        private static uint trace_saved_version;
        private static bool trace_file_failed;
        private static bool status_file_failed;
        private static readonly Control preview_dispatcher = new Control();
        private static readonly MethodInvoker preview_callback = dispatch_preview;
        private static int preview_queued;

        // RobotStudio requires this exact entrypoint spelling.
        public static void AddinMain()
        {
            Invariant.require(!initialized, "One add-in instance per RobotStudio process.");
            Invariant.require(report_chars_max >= messages_max * 512, "Report capacity.");
            initialized = true;
            status_path = Path.Combine(Path.GetDirectoryName(typeof(Entry).Assembly.Location),
                "status.txt");
            trace_path = Path.Combine(Path.GetDirectoryName(typeof(Entry).Assembly.Location),
                "position_trace.txt");
            create_commands();
            preview_dispatcher.Visible = false;
            IntPtr preview_handle = preview_dispatcher.Handle;
            Invariant.require(preview_handle != IntPtr.Zero, "Preview dispatcher handle created.");
            synchronizer.preview_requested = schedule_preview;
            view.refresh.Click += request_refresh;
            view.toggle.Click += toggle_from_form;
            timer.Interval = Limits.timer_interval_ms;
            timer.Tick += timer_tick;
            Project.ActiveProjectChanged += synchronizer.active_project_changed;
            drag_input.start();
            UIEnvironment.Exited += shutdown;
            report("Loaded Linked Motor Sync 1.0.0 for RobotStudio 2025.5.");
            timer.Start();
        }

        private static void schedule_preview()
        {
            Invariant.require(initialized, "Preview dispatcher initialized.");
            if (exiting) return;
            Invariant.require(preview_dispatcher.IsHandleCreated, "Preview UI handle exists.");
            if (Interlocked.CompareExchange(ref preview_queued, 1, 0) != 0) return;
            preview_dispatcher.BeginInvoke(preview_callback);
        }

        private static void dispatch_preview()
        {
            Invariant.require(initialized, "Preview callback has runtime owner.");
            Invariant.require(!preview_dispatcher.InvokeRequired, "Preview runs on the UI thread.");
            Interlocked.Exchange(ref preview_queued, 0);
            if (exiting) return;
            synchronizer.preview_tick();
        }

        private static void create_commands()
        {
            Invariant.require(initialized, "Startup owns command creation.");
            Invariant.require(panel_button != null, "Panel command initialized.");
            panel_button.DefaultEnabled = true;
            panel_button.HelpText = "Open linked motor synchronization controls and status.";
            panel_button.ExecuteCommand += show_status;
            panel_button.Image = load_image("LinkedMotorSync.Icon16.png");
            panel_button.LargeImage = load_image("LinkedMotorSync.Icon32.png");
            UIEnvironment.CommandBarControls.Add(panel_button);
            RibbonTab tab = UIEnvironment.RibbonTabs["AddIns"];
            Invariant.require(tab != null, "RobotStudio owns the Add-Ins ribbon tab.");
            RibbonGroup group = new RibbonGroup("LinkedMotorSync.Group", "Linked Motors");
            group.Controls.Add(panel_button);
            group.SetControlLayout(panel_button, new RibbonControlLayout[] {
                RibbonControlLayout.Large });
            tab.Groups.Add(group);
            panel.PreferredSize = new System.Drawing.Size(430, 580);
            view.MinimumSize = new System.Drawing.Size(320, 240);
            panel.CloseButtonBehavior = CloseButtonBehavior.Hide;
            panel.Visible = false;
            UIEnvironment.Windows.Add(panel);
        }

        private static System.Drawing.Image load_image(string resource_name)
        {
            Invariant.require(resource_name != null, "Icon resource named.");
            System.Reflection.Assembly assembly = typeof(Entry).Assembly;
            using (Stream stream = assembly.GetManifestResourceStream(resource_name))
            {
                Invariant.require(stream != null, "Embedded icon resource exists.");
                using (System.Drawing.Image source = System.Drawing.Image.FromStream(stream))
                {
                    return new System.Drawing.Bitmap(source);
                }
            }
        }

        private static void timer_tick(object sender, EventArgs arguments)
        {
            Invariant.require(sender == timer, "Timer owns runtime ticks.");
            Invariant.require(initialized, "Runtime initialized before ticks.");
            if (exiting) return;
            synchronizer.tick();
            long now_ms = synchronizer.clock.ElapsedMilliseconds;
            if (now_ms < snapshot_next_ms) return;
            snapshot_next_ms = now_ms + 1000;
            update_snapshot();
            update_trace();
        }

        private static void update_trace()
        {
            Invariant.require(synchronizer.trace.count <= PositionTrace.capacity,
                "Trace output bounded by ring capacity.");
            Invariant.require(trace_path != null, "Trace output path initialized.");
            if (trace_file_failed) return;
            if (trace_saved_version == synchronizer.trace.version) return;
            snapshot.Clear();
            append_line("Linked Motor Sync position trace (latest 256 samples).");
            append_line("time_ms phase operation master follower " +
                "master_position follower_position unit");
            for (int index = 0; index < synchronizer.trace.count; index++)
            {
                PositionSample sample;
                synchronizer.trace.read(index, out sample);
                double scale = sample.prismatic ? 1000.0 : 180.0 / Math.PI;
                append_line(string.Format(CultureInfo.InvariantCulture,
                    "{0} {1} op={2} {3} {4} master={5:F6} follower={6:F6} {7}",
                    sample.time_ms, sample.phase, sample.operation, sample.master_name,
                    sample.follower_name, sample.master_si * scale, sample.follower_si * scale,
                    sample.prismatic ? "mm" : "deg"));
            }
            try
            {
                File.WriteAllText(trace_path, snapshot.ToString(), Encoding.UTF8);
                trace_saved_version = synchronizer.trace.version;
            }
            catch (IOException error) { trace_failure(error); }
            catch (UnauthorizedAccessException error) { trace_failure(error); }
        }

        private static void trace_failure(Exception error)
        {
            Invariant.require(error != null, "Trace IO error reason supplied.");
            Invariant.require(!trace_file_failed, "Trace output disabled once on failure.");
            trace_file_failed = true;
            report("Position trace unavailable: " + error.Message);
        }

        private static void update_snapshot()
        {
            Invariant.require(snapshot.Capacity >= report_chars_max, "Report buffer preallocated.");
            Invariant.require(synchronizer.discovery.binding_count <= Limits.bindings_max,
                "Report binding count bounded.");
            snapshot.Clear();
            append_line("Linked Motor Sync 1.0.0 | RobotStudio 2025.5");
            append_line("Updated: " + DateTimeOffset.Now.ToString(
                "O", CultureInfo.InvariantCulture));
            append_line(synchronizer.enabled ? "Enabled" : "Disabled");
            append_line(synchronizer.status);
            append_line("Station follower previews: live, without VC writes.");
            append_line("VC writes occur after mouse release, settling, and native master commit.");
            append_line("Simulation: " + Simulator.State);
            append_line("Tolerance: 0.01 mm / 0.00001 rad. Equal joint coordinates; no offset.");
            for (int index = 0; index < synchronizer.discovery.binding_count; index++)
            {
                append_binding(synchronizer.discovery.bindings[index]);
            }
            append_line("Recent diagnostics:");
            for (int index = 0; index < messages_count; index++)
            {
                int position = (message_next - messages_count + index + messages_max)
                    % messages_max;
                append_line(messages[position]);
            }
            string text = snapshot.ToString();
            if (panel.Visible) view.text.Text = text;
            view.toggle.Text = synchronizer.enabled ? "Disable synchronization"
                : "Enable synchronization";
            if (!synchronizer.changed) return;
            if (status_file_failed)
            {
                synchronizer.changed = false;
                return;
            }
            try
            {
                File.WriteAllText(status_path, text, Encoding.UTF8);
                synchronizer.changed = false;
            }
            catch (IOException error) { report_file_failure(error); }
            catch (UnauthorizedAccessException error) { report_file_failure(error); }
        }

        private static void append_binding(Binding binding)
        {
            Invariant.require(binding != null, "Report binding supplied.");
            Invariant.require(binding.graph.count <= Limits.links_max, "Report pairs bounded.");
            append_line("");
            append_line(binding.slot.station_controller.Name + " / " + binding.mechanism.Name);
            append_line((binding.failed ? "ERROR: " : "") + binding.status);
            if (binding.suspended) append_line("Paused during controller execution or simulation.");
            append_line("Verified updates: " + binding.verified_count);
            append_line("Completed controller writes: " + binding.controller_writes);
            append_line("Station-only repairs: " + binding.station_repairs);
            append_line("Live station previews: " + binding.preview_updates);
            for (int index = 0; index < binding.graph.count; index++)
            {
                Link link = binding.graph.links[index];
                append_line(string.Format(CultureInfo.InvariantCulture,
                    "  {0} [joint {1}] -> {2} [joint {3}]", binding.master_names[index],
                    link.master_index + 1, binding.follower_names[index], link.follower_index + 1));
                if (!binding.validated) continue;
                int follower = link.follower_index;
                bool prismatic = binding.joint_types[follower] == JointType.Prismatic;
                double value = LinkGraph.to_controller(binding.expected[follower], prismatic);
                append_line("    Last requested: " + value.ToString("F6",
                    CultureInfo.InvariantCulture) + (prismatic ? " mm" : " deg"));
                if (binding.readback_observed)
                {
                    append_line("    Last controller readback: " + binding.readback[follower]
                        .ToString("F6", CultureInfo.InvariantCulture)
                        + (prismatic ? " mm" : " deg"));
                }
            }
        }

        private static void append_line(string text)
        {
            Invariant.require(text != null, "Report line supplied.");
            Invariant.require(snapshot.Length <= report_chars_max, "Report bound before append.");
            int count = Math.Min(text.Length, 512);
            int available = report_chars_max - snapshot.Length - 2;
            if (available < count) return;
            snapshot.Append(text, 0, count);
            snapshot.Append("\r\n");
            Invariant.require(snapshot.Length <= report_chars_max, "Report bound after append.");
        }

        private static void report(string message)
        {
            Invariant.require(message != null, "Diagnostic reason supplied.");
            Invariant.require(message_next < messages_max, "Diagnostic ring index bounded.");
            string bounded = message.Length <= 512 ? message : message.Substring(0, 512);
            messages[message_next] = DateTimeOffset.Now.ToString("HH:mm:ss zzz",
                CultureInfo.InvariantCulture) + " " + bounded;
            message_next = (message_next + 1) % messages_max;
            messages_count = Math.Min(messages_count + 1, messages_max);
            Logger.AddMessage(new LogMessage("Linked Motor Sync: " + bounded));
        }

        private static void report_file_failure(Exception error)
        {
            Invariant.require(error != null, "File failure reason supplied.");
            Invariant.require(!status_file_failed, "Status output disabled once on failure.");
            // A failed diagnostic file must not trigger retries or more filesystem traffic.
            status_file_failed = true;
            synchronizer.changed = false;
            report("Cannot write status file: " + error.Message);
        }

        private static void toggle_from_form(object sender, EventArgs arguments)
        {
            Invariant.require(sender == view.toggle, "Status toggle owns event.");
            Invariant.require(initialized, "UI initialized.");
            toggle();
        }

        private static void toggle()
        {
            Invariant.require(initialized, "Commands available after startup.");
            Invariant.require(!exiting, "No toggle during shutdown.");
            synchronizer.enabled = !synchronizer.enabled;
            if (synchronizer.enabled) synchronizer.refresh_requested = true;
            synchronizer.changed = true;
            report(synchronizer.enabled ? "Synchronization enabled." : "Synchronization disabled.");
        }

        private static void request_refresh(object sender, EventArgs arguments)
        {
            Invariant.require(sender == view.refresh, "Refresh button owns event.");
            Invariant.require(initialized, "UI initialized.");
            synchronizer.refresh_requested = true;
        }

        private static void show_status(object sender, ExecuteCommandEventArgs arguments)
        {
            Invariant.require(arguments != null, "Command arguments supplied.");
            Invariant.require(initialized, "UI initialized.");
            if (!panel.Visible)
            {
                panel.Dock(DockStyle.Right);
                panel.Visible = true;
            }
            panel.ActiveTab = true;
            update_snapshot();
        }

        private static void shutdown(object sender, EventArgs arguments)
        {
            Invariant.require(initialized, "Shutdown follows initialization.");
            Invariant.require(!exiting, "Shutdown runs once.");
            exiting = true;
            synchronizer.enabled = false;
            synchronizer.cancel_visual_batch();
            timer.Stop();
            synchronizer.preview_requested = null;
            Project.ActiveProjectChanged -= synchronizer.active_project_changed;
            drag_input.stop();
            if (!synchronizer.discovery.active_operation()) synchronizer.discovery.release();
            // An outstanding SDK task cannot be cancelled; process exit owns remaining handles.
            panel.Dispose();
            timer.Dispose();
            preview_dispatcher.Dispose();
        }
    }
}
