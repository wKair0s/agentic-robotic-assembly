param(
    [ValidatePattern('^\d+$')]
    [string]$Serial = '207000139786',
    [string]$PreviewPython
)

$ErrorActionPreference = 'Stop'
$vswhere = Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio\Installer\vswhere.exe'
if (-not (Test-Path -LiteralPath $vswhere)) {
    throw 'Visual Studio Installer (vswhere.exe) was not found.'
}

$vsInstallation = & $vswhere -latest -version '[16.0,17.0)' -products '*' -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
if (-not $vsInstallation) {
    throw 'Visual Studio 2019 with the C++ x64 toolchain was not found.'
}
$cameraCmake = Join-Path $vsInstallation 'Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin\cmake.exe'
if (-not (Test-Path -LiteralPath $cameraCmake)) {
    throw 'The Visual Studio CMake component was not found.'
}

$buildDirectory = Join-Path $PSScriptRoot 'build'
& $cameraCmake -S $PSScriptRoot -B $buildDirectory -G 'Visual Studio 16 2019' -A x64
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
& $cameraCmake --build $buildDirectory --config Release
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

$captureRoot = Join-Path $PSScriptRoot 'captures'
New-Item -ItemType Directory -Path $captureRoot -Force | Out-Null
$captureDirectory = Join-Path $captureRoot (Get-Date -Format 'yyyyMMdd-HHmmss-fff')
$captureExecutable = Join-Path $buildDirectory 'Release\fm811_capture.exe'

# The existing native demo receives an ASCII relative output path.
Push-Location -LiteralPath $PSScriptRoot
try {
    $relativeCaptureDirectory = Join-Path 'captures' (Split-Path -Leaf $captureDirectory)
    & $captureExecutable $Serial $relativeCaptureDirectory
    $captureExitCode = $LASTEXITCODE
} finally {
    Pop-Location
}
if ($captureExitCode -ne 0) { exit $captureExitCode }
Write-Host "Saved capture to $captureDirectory"

if (-not $PreviewPython) {
    $workspacePython = Join-Path $PSScriptRoot '.venv\Scripts\python.exe'
    $installedPython = Join-Path $env:USERPROFILE '.cache\codex-runtimes\codex-primary-runtime\dependencies\python\python.exe'
    if (Test-Path -LiteralPath $workspacePython) {
        $PreviewPython = $workspacePython
    } elseif (Test-Path -LiteralPath $installedPython) {
        $PreviewPython = $installedPython
    } else {
        $PreviewPython = 'python.exe'
    }
}
Push-Location -LiteralPath $PSScriptRoot
try {
    & $PreviewPython -m perception.convert_capture $captureDirectory
    if ($LASTEXITCODE -ne 0) {
        throw "PNG conversion failed. Raw capture remains saved in $captureDirectory."
    }
    Write-Host 'PNG files: rgb.png, depth16.png, depth-preview.png'
    & $PreviewPython -m perception.depth_to_rgb $captureDirectory
    if ($LASTEXITCODE -ne 0) { throw "Depth-to-RGB registration failed. Raw data remains in $captureDirectory." }
    & $PreviewPython -m perception.workspace_scene $captureDirectory
    if ($LASTEXITCODE -ne 0) { throw "Workspace scene analysis failed. Raw data remains in $captureDirectory." }
    & $PreviewPython -m perception.analyze_scene $captureDirectory
    if ($LASTEXITCODE -ne 0) {
        throw "RGB-D scene analysis failed. The raw capture remains in $captureDirectory."
    }
    Write-Host 'Scene outputs: rgb_on_depth.ppm, rgbd_points_mm.ply, scene.json, scene_overlay.png'
} finally {
    Pop-Location
}
