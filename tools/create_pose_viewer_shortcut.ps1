param([string]$Pythonw = '', [switch]$Force)
$ErrorActionPreference = 'Stop'
$repository = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..')).Path
if (-not $Pythonw) {
    $Pythonw = (Get-Command pythonw.exe -ErrorAction Stop).Source
}
$Pythonw = (Resolve-Path -LiteralPath $Pythonw).Path
$launcher = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot 'pose_viewer_launcher.pyw')).Path
$destination = Join-Path $repository 'BIOBUZZ Pose Viewer.lnk'
if ((Test-Path -LiteralPath $destination) -and -not $Force) {
    throw "Shortcut already exists: $destination. Use -Force to replace it."
}
$shell = New-Object -ComObject WScript.Shell
$shortcut = $shell.CreateShortcut($destination)
$shortcut.TargetPath = $Pythonw
$shortcut.Arguments = '"' + $launcher + '" --mode advanced'
$shortcut.WorkingDirectory = $repository
$shortcut.Description = 'BIOBUZZ pose viewer: live robot or drag a saved loop CSV into the window'
$shortcut.IconLocation = $Pythonw + ',0'
$shortcut.Save()
Write-Output "Created $destination"
Write-Output 'Double-click it to open. Right-click the shortcut -> Show more options -> Pin to taskbar (if offered).'
Write-Output 'Otherwise keep this shortcut handy and pin it manually using Windows. Do not pin pythonw.exe by itself.'
