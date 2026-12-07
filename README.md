# Linked Motor Sync

An add-in for **ABB RobotStudio 2025.5** that keeps linked motor joint positions synchronized
when you drag a mechanism connected to a virtual controller.

Linked pairs are discovered automatically from the controller's Motion configuration.
Followers move with their masters in the station view. After dragging stops, the add-in updates
the virtual controller and checks its position readback.

## Install

When upgrading, uninstall the previous Linked Motor Sync package and restart RobotStudio first.

1. Download [Linked-Motor-Sync-1.0.0.rspak][installer].
2. In RobotStudio, choose **Add-Ins → Install** and select the package.
3. Restart RobotStudio, then open your station.
4. On the **Add-Ins** tab, select **Linked Motor Sync** to open its control/status panel.

Synchronization is enabled automatically for supported virtual controllers. The panel lists
detected pairs and errors, and provides **Disable synchronization** and **Refresh mappings**.

## Use

With RAPID and station simulation stopped, drag the master joint. The follower tracks it live
in the station; virtual-controller positions update after release. Test with motors off and
check the resulting values on the Virtual FlexPendant.

The add-in uses equal master/follower joint coordinates, with no offset. It supports linked
joints of the same type in one mechanism. It operates on station virtual controllers only and
leaves controller configuration, calibration, transmission settings, and RAPID programs unchanged.

To remove it, disable synchronization, uninstall the package in RobotStudio's Add-Ins browser,
and restart RobotStudio.

For development, see [Build instructions](docs/BUILD.md), [Testing](docs/TESTING.md), and
[Release notes](CHANGELOG.md).

[MIT license](LICENSE).

[installer]: dist/Linked-Motor-Sync-1.0.0.rspak?raw=true
