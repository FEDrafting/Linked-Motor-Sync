$ErrorActionPreference = 'Stop'
$workspace_path = Split-Path -Parent $PSScriptRoot
$assets_path = Join-Path $workspace_path 'assets'
$source_path = Join-Path $assets_path 'linked_motors_toolbar_v3.png'
$target_path = Join-Path $assets_path 'LinkedMotorSync.ico'
Add-Type -AssemblyName System.Drawing
$source = [Drawing.Image]::FromFile($source_path)
$sizes = @(16, 32, 48, 256)
$images = [byte[][]]::new(4)
try {
    for ($index = 0; $index -lt 4; $index++) {
        $size = $sizes[$index]
        $bitmap = [Drawing.Bitmap]::new($size, $size)
        try {
            $graphics = [Drawing.Graphics]::FromImage($bitmap)
            try {
                $graphics.Clear([Drawing.Color]::Transparent)
                $graphics.InterpolationMode = [Drawing.Drawing2D.InterpolationMode]::HighQualityBicubic
                $scale = [Math]::Min($size / $source.Width, $size / $source.Height)
                $width = [int][Math]::Round($source.Width * $scale)
                $height = [int][Math]::Round($source.Height * $scale)
                $graphics.DrawImage($source, [int](($size - $width) / 2),
                    [int](($size - $height) / 2), $width, $height)
            } finally {
                $graphics.Dispose()
            }
            $memory = [IO.MemoryStream]::new()
            try {
                $bitmap.Save($memory, [Drawing.Imaging.ImageFormat]::Png)
                $images[$index] = $memory.ToArray()
            } finally {
                $memory.Dispose()
            }
        } finally {
            $bitmap.Dispose()
        }
    }
} finally {
    $source.Dispose()
}
$stream = [IO.File]::Open($target_path, [IO.FileMode]::Create, [IO.FileAccess]::Write)
$writer = [IO.BinaryWriter]::new($stream)
try {
    $writer.Write([uint16]0)
    $writer.Write([uint16]1)
    $writer.Write([uint16]4)
    $offset = 6 + 16 * 4
    for ($index = 0; $index -lt 4; $index++) {
        $dimension = $sizes[$index] % 256
        $writer.Write([byte]$dimension)
        $writer.Write([byte]$dimension)
        $writer.Write([uint16]0)
        $writer.Write([uint16]1)
        $writer.Write([uint16]32)
        $writer.Write([uint32]$images[$index].Length)
        $writer.Write([uint32]$offset)
        $offset += $images[$index].Length
    }
    for ($index = 0; $index -lt 4; $index++) { $writer.Write($images[$index]) }
} finally {
    $writer.Dispose()
    $stream.Dispose()
}
Write-Output $target_path
