$ErrorActionPreference = 'Stop'
$workspace_path = Split-Path -Parent $PSScriptRoot
$manifest_path = Join-Path $workspace_path 'packaging/manifest.xml'
$manifest = [xml](Get-Content -LiteralPath $manifest_path -Raw)
$release_version = [string]$manifest.DistributionPackage.DisplayVersion
if ($release_version -notmatch '^\d+\.\d+\.\d+$') { throw 'Invalid source release version.' }
$artifacts_path = Join-Path $workspace_path 'artifacts'
New-Item -ItemType Directory -Path $artifacts_path -Force | Out-Null
$archive_path = Join-Path $artifacts_path ("LinkedMotorSync.Source-$release_version.zip")
$source_paths = @('README.md', 'CHANGELOG.md', 'LinkedMotorSync.csproj', '.editorconfig',
    '.gitattributes', '.gitignore', 'assets/linked_motors_toolbar_v3.png',
    'assets/linked_motors_16.png', 'assets/linked_motors_32.png', 'assets/LinkedMotorSync.ico',
    'assets/icon_prompt_v3.txt')
$installers = @(Get-ChildItem -LiteralPath (Join-Path $workspace_path 'dist') `
    -Filter 'Linked-Motor-Sync-*.rspak' -File)
if ($installers.Count -gt 32) { throw 'Installer archive exceeds version capacity.' }
foreach ($installer in $installers) { $source_paths += 'dist/' + $installer.Name }
if (Test-Path -LiteralPath (Join-Path $workspace_path 'LICENSE')) { $source_paths += 'LICENSE' }
$source_roots = @('src', 'tests', 'tools', 'docs', 'packaging', '.github')
foreach ($source_root in $source_roots) {
    $source_root_path = Join-Path $workspace_path $source_root
    $source_files = @(Get-ChildItem -LiteralPath $source_root_path -File -Recurse)
    foreach ($source_file in $source_files) {
        $relative_path = $source_file.FullName.Substring($workspace_path.Length + 1)
        $relative_path = $relative_path.Replace([IO.Path]::DirectorySeparatorChar, [char]'/')
        $source_paths += $relative_path
    }
}
if ($source_paths.Count -gt 512) { throw 'Public source archive exceeds file capacity.' }
Add-Type -AssemblyName System.IO.Compression.FileSystem
$archive_stream = [IO.File]::Open($archive_path, [IO.FileMode]::Create, [IO.FileAccess]::ReadWrite)
try {
    $archive_mode = [IO.Compression.ZipArchiveMode]::Create
    $archive = [IO.Compression.ZipArchive]::new($archive_stream, $archive_mode)
    try {
        foreach ($relative_path in $source_paths) {
            $source_path = Join-Path $workspace_path $relative_path
            [IO.Compression.ZipFileExtensions]::CreateEntryFromFile($archive, $source_path,
                $relative_path, [IO.Compression.CompressionLevel]::Optimal) | Out-Null
        }
    } finally { $archive.Dispose() }
} finally { $archive_stream.Dispose() }
Write-Output "Public source archive: $archive_path ($($source_paths.Count) files)"
