$ErrorActionPreference = 'Stop'
$workspace_path = Split-Path -Parent $PSScriptRoot
$source_path = Join-Path $workspace_path 'src'
$source_files = @(Get-ChildItem -LiteralPath $source_path -Filter '*.cs' -File)
if ($source_files.Count -gt 32) { throw 'Source file capacity exceeded.' }
$methods_count = 0
$assertions_count = 0
$method_pattern = '^        (internal|public|private) (static )?([\w<>\[\]]+ )?\w+\('

for ($file_index = 0; $file_index -lt $source_files.Count; $file_index++) {
    $source_file = $source_files[$file_index]
    $source_lines = @(Get-Content -LiteralPath $source_file.FullName)
    if ($source_lines.Count -gt 1000) { throw "Source file too large: $($source_file.Name)" }
    for ($line_index = 0; $line_index -lt $source_lines.Count; $line_index++) {
        $line = $source_lines[$line_index]
        if ($line.Length -gt 100) {
            throw "$($source_file.Name):$($line_index + 1): exceeds 100 columns."
        }
        if ($line -match 'Invariant\.require\(') { $assertions_count++ }
        if ($line -notmatch $method_pattern) { continue }
        $methods_count++
        $found_end = $false
        for ($end_index = $line_index + 1; $end_index -lt $source_lines.Count; $end_index++) {
            if ($source_lines[$end_index] -ne '        }') { continue }
            $method_lines = $end_index - $line_index + 1
            if ($method_lines -gt 70) {
                throw "$($source_file.Name):$($line_index + 1): exceeds 70 function lines."
            }
            $found_end = $true
            break
        }
        if (!$found_end) { throw "Cannot find method end: $($source_file.Name)" }
    }
}
if ($methods_count -eq 0) { throw 'No production methods found.' }
if ($assertions_count -lt 2 * $methods_count) { throw 'Assertion density is below two per method.' }
Write-Output ('PASS: 100 columns, 70 function lines, ' +
    "$assertions_count assertions / $methods_count methods.")
