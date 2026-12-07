# Building

The add-in targets .NET Framework 4.8 and the RobotStudio 2025.5 SDK. It has no NuGet dependencies.

## Full build

On Windows, install Visual Studio 2022/MSBuild, the .NET Framework 4.8 targeting pack, and
RobotStudio 2025.5. ABB SDK assemblies are read from the installed RobotStudio; they are not
included in this repository or the distribution package.

From the repository root:

```powershell
powershell -ExecutionPolicy Bypass -File tools/build.ps1
```

For a different installation directory:

```powershell
powershell -ExecutionPolicy Bypass -File tools/build.ps1 -RobotStudioBin 'C:\path\to\Bin'
```

The build checks style, compiles Release with checked arithmetic and warnings as errors,
runs the tests, and validates package metadata with RobotStudio's installer parser.
Generated output is under `artifacts/`; the installable file is
`Linked-Motor-Sync-1.0.1.rspak`.
After validation, the installer is also copied to `dist/`. Installers in that folder are tracked
in Git so a GitHub Desktop push includes the download linked from the README.

## Tests without RobotStudio

On Windows with .NET Framework 4.8 installed:

```powershell
powershell -ExecutionPolicy Bypass -File tools/test.ps1
```

This runs the style check, core tests, and adapter tests using test-only SDK doubles. It neither
loads ABB assemblies nor connects to a controller. GitHub CI is configured to run this command.
The complete SDK build and loaded-client checks require an installed RobotStudio.

## Source layout

- `src/`: synchronization, configuration discovery, SDK adapters, and UI.
- `tests/`: core tests, adapter regressions, and SDK doubles.
- `packaging/`: RobotStudio package and add-in registration metadata.
- `assets/`: toolbar icons, the standalone Windows icon, and their source artwork.
- `tools/`: build, test, icon generation, package validation, and source export.

Owned code follows TigerStyle: bounded work and storage, no recursion, short functions,
explicit units, and Release-active assertions for programmer errors. Operational SDK and
configuration failures are handled separately. SDK, WinForms, discovery, and diagnostic
boundaries allocate managed memory; this host cannot guarantee zero allocation after startup.

To create the public source archive after building:

```powershell
powershell -ExecutionPolicy Bypass -File tools/export_source.ps1
```

Publish that source tree to the repository and attach the `.rspak` to release `v1.0.1`.
Run the client checks in [Testing](TESTING.md) before marking the release verified.
