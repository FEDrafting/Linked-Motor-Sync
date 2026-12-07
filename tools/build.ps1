param(
    [string]$RobotStudioBin = 'C:\Program Files (x86)\ABB\RobotStudio 2025\Bin'
)
$ErrorActionPreference = 'Stop'
$workspace_path = Split-Path -Parent $PSScriptRoot
$artifacts_path = Join-Path $workspace_path 'artifacts'
$release_path = Join-Path $artifacts_path 'release'
$compiler_path = Join-Path $env:WINDIR 'Microsoft.NET\Framework64\v4.0.30319\csc.exe'
$sdk_assembly_path = Join-Path $RobotStudioBin 'ABB.Robotics.RobotStudio.Stations.dll'
if (!(Test-Path -LiteralPath $sdk_assembly_path)) { throw 'RobotStudio 2025.5 SDK not found.' }
$sdk_version = (Get-Item -LiteralPath $sdk_assembly_path).VersionInfo.FileVersion
if (!$sdk_version.StartsWith('25.5.', [StringComparison]::Ordinal)) {
    throw "Expected SDK 25.5; found $sdk_version."
}
New-Item -ItemType Directory -Force -Path $release_path | Out-Null
& (Join-Path $PSScriptRoot 'test.ps1')
& (Join-Path $PSScriptRoot 'build_icons.ps1')

$msbuild_path = 'C:\Program Files\Microsoft Visual Studio\2022\Community\MSBuild\Current\Bin'
$msbuild_path = Join-Path $msbuild_path 'MSBuild.exe'
if (!(Test-Path -LiteralPath $msbuild_path)) {
    $msbuild_command = Get-Command MSBuild.exe -ErrorAction Stop
    $msbuild_path = $msbuild_command.Source
}
$project_path = Join-Path $workspace_path 'LinkedMotorSync.csproj'
& $msbuild_path $project_path /nologo /t:Rebuild /p:Configuration=Release `
    "/p:RobotStudioBin=$RobotStudioBin" /verbosity:minimal
if ($LASTEXITCODE -ne 0) { throw 'Release build failed.' }

& (Join-Path $PSScriptRoot 'build_package.ps1') -RobotStudioBin $RobotStudioBin
