param(
    [string]$RobotStudioBin = 'C:\Program Files (x86)\ABB\RobotStudio 2025\Bin'
)
$ErrorActionPreference = 'Stop'
$workspace_path = Split-Path -Parent $PSScriptRoot
$artifacts_path = Join-Path $workspace_path 'artifacts'
$manifest_path = Join-Path $workspace_path 'packaging/manifest.xml'
$manifest = [xml](Get-Content -LiteralPath $manifest_path -Raw)
$release_version = [string]$manifest.DistributionPackage.DisplayVersion
if ($release_version -notmatch '^\d+\.\d+\.\d+$') { throw 'Invalid package version.' }
$package_root = "Linked-Motor-Sync-$release_version"
$package_path = Join-Path $artifacts_path ($package_root + '.rspak')
$compiler_path = Join-Path $env:WINDIR 'Microsoft.NET\Framework64\v4.0.30319\csc.exe'
$validator_path = Join-Path $artifacts_path 'validate_package.exe'
Add-Type -AssemblyName System.IO.Compression.FileSystem
$entries = @(
    @('packaging/manifest.xml', 'manifest.xml'),
    @('packaging/LinkedMotorSync.rsaddin', 'RobotStudio/Add-In/LinkedMotorSync.rsaddin'),
    @('artifacts/release/LinkedMotorSync.dll', 'RobotStudio/Add-In/LinkedMotorSync.dll'),
    @('README.md', 'README.md')
)
if (Test-Path -LiteralPath (Join-Path $workspace_path 'LICENSE')) {
    $entries += ,@('LICENSE', 'LICENSE')
}
if ($entries.Count -lt 4 -or $entries.Count -gt 5) { throw 'Unexpected package entry count.' }
$stream = [IO.File]::Open($package_path, [IO.FileMode]::Create, [IO.FileAccess]::ReadWrite)
try {
    $archive = [IO.Compression.ZipArchive]::new($stream, [IO.Compression.ZipArchiveMode]::Create)
    try {
        for ($index = 0; $index -lt $entries.Count; $index++) {
            $source_path = Join-Path $workspace_path $entries[$index][0]
            if (!(Test-Path -LiteralPath $source_path -PathType Leaf)) {
                throw "Missing package input: $source_path"
            }
            $target_path = $package_root + '/' + $entries[$index][1]
            [IO.Compression.ZipFileExtensions]::CreateEntryFromFile(
                $archive, $source_path, $target_path,
                [IO.Compression.CompressionLevel]::Optimal) | Out-Null
        }
    } finally {
        $archive.Dispose()
    }
} finally {
    $stream.Dispose()
}
$validator_source = Join-Path $PSScriptRoot 'validate_package.cs'
& $compiler_path /nologo /warn:4 /warnaserror "/out:$validator_path" `
    /r:System.Xml.Linq.dll /r:System.IO.Compression.dll `
    /r:System.IO.Compression.FileSystem.dll $validator_source
if ($LASTEXITCODE -ne 0) { throw 'Package validator build failed.' }
& $validator_path $package_path $RobotStudioBin | Tee-Object `
    -FilePath (Join-Path $artifacts_path 'package_validation.txt')
if ($LASTEXITCODE -ne 0) { throw 'RobotStudio package parser rejected the package.' }
$download_path = Join-Path $workspace_path 'dist'
New-Item -ItemType Directory -Path $download_path -Force | Out-Null
Copy-Item -LiteralPath $package_path -Destination (Join-Path $download_path ($package_root + '.rspak'))
Get-FileHash -LiteralPath $package_path -Algorithm SHA256 | Format-List
