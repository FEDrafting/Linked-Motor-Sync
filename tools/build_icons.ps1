$ErrorActionPreference = 'Stop'
$workspace_path = Split-Path -Parent $PSScriptRoot
$assets_path = Join-Path $workspace_path 'assets'
$source_path = Join-Path $assets_path 'linked_motors_toolbar_v3.png'
if (!(Test-Path -LiteralPath $source_path)) { throw 'Generated icon source is missing.' }
Add-Type -AssemblyName System.Drawing
$source = [Drawing.Image]::FromFile($source_path)
try {
    $sizes = @(16, 32)
    for ($index = 0; $index -lt 2; $index++) {
        $size = $sizes[$index]
        $bitmap = [Drawing.Bitmap]::new($size, $size, [Drawing.Imaging.PixelFormat]::Format32bppArgb)
        try {
            $graphics = [Drawing.Graphics]::FromImage($bitmap)
            try {
                $graphics.Clear([Drawing.Color]::Transparent)
                $graphics.InterpolationMode = [Drawing.Drawing2D.InterpolationMode]::HighQualityBicubic
                $scale = [Math]::Min($size / $source.Width, $size / $source.Height)
                $width = [int][Math]::Round($source.Width * $scale)
                $height = [int][Math]::Round($source.Height * $scale)
                $left = [int][Math]::Floor(($size - $width) / 2)
                $top = [int][Math]::Floor(($size - $height) / 2)
                $graphics.DrawImage($source, $left, $top, $width, $height)
            } finally {
                $graphics.Dispose()
            }
            $target_path = Join-Path $assets_path ("linked_motors_$size.png")
            $bitmap.Save($target_path, [Drawing.Imaging.ImageFormat]::Png)
        } finally {
            $bitmap.Dispose()
        }
    }
} finally {
    $source.Dispose()
}
Write-Output 'Generated transparent 16 px and 32 px toolbar assets.'
