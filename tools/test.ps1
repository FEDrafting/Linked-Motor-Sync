$ErrorActionPreference = 'Stop'
$workspace_path = Split-Path -Parent $PSScriptRoot
$artifacts_path = Join-Path $workspace_path 'artifacts'
$compiler_path = Join-Path $env:WINDIR 'Microsoft.NET\Framework64\v4.0.30319\csc.exe'
New-Item -ItemType Directory -Force -Path $artifacts_path | Out-Null
& (Join-Path $PSScriptRoot 'check_style.ps1')

$tests_path = Join-Path $artifacts_path 'core_tests.exe'
$test_sources = @('tests/core_tests.cs', 'src/invariant.cs', 'src/link_graph.cs',
    'src/axis_map.cs', 'src/work_signal.cs', 'src/interaction_gate.cs', 'src/position_trace.cs',
    'src/sync_decision.cs')
for ($index = 0; $index -lt $test_sources.Count; $index++) {
    $test_sources[$index] = Join-Path $workspace_path $test_sources[$index]
}
& $compiler_path /nologo /noconfig /r:System.dll /r:System.Core.dll /langversion:5 `
    /optimize+ /checked+ /warn:4 /warnaserror "/out:$tests_path" $test_sources
if ($LASTEXITCODE -ne 0) { throw 'Test build failed.' }
& $tests_path | Tee-Object -FilePath (Join-Path $artifacts_path 'automated_test_results.txt')
if ($LASTEXITCODE -ne 0) { throw 'Automated tests failed.' }
$adapter_tests_path = Join-Path $artifacts_path 'adapter_tests.exe'
$adapter_sources = @('tests/adapter_tests.cs', 'tests/sdk_stubs.cs',
    'src/invariant.cs', 'src/link_graph.cs', 'src/axis_map.cs', 'src/work_signal.cs',
    'src/interaction_gate.cs', 'src/position_trace.cs', 'src/sync_decision.cs',
    'src/binding.cs', 'src/controller_axes.cs', 'src/discovery.cs',
    'src/synchronizer.cs', 'src/visual_batch.cs')
for ($index = 0; $index -lt $adapter_sources.Count; $index++) {
    $adapter_sources[$index] = Join-Path $workspace_path $adapter_sources[$index]
}
& $compiler_path /nologo /noconfig /r:System.dll /r:System.Core.dll /langversion:5 `
    /optimize+ /checked+ /warn:4 /warnaserror "/out:$adapter_tests_path" $adapter_sources
if ($LASTEXITCODE -ne 0) { throw 'Adapter test build failed.' }
& $adapter_tests_path | Tee-Object -FilePath (Join-Path $artifacts_path 'adapter_test_results.txt')
if ($LASTEXITCODE -ne 0) { throw 'Adapter tests failed.' }
