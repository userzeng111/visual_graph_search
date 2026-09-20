param([Parameter(Mandatory=$true)][int]$TargetProcessId, [Parameter(Mandatory=$true)][string]$OutputDir)
$ErrorActionPreference = 'Stop'
Add-Type -AssemblyName System.Drawing
Add-Type @'
using System;
using System.Runtime.InteropServices;
public class VtkMouseCheck {
  [StructLayout(LayoutKind.Sequential)] public struct Rect { public int Left,Top,Right,Bottom; }
  [DllImport("user32.dll")] public static extern bool GetWindowRect(IntPtr h, out Rect r);
  [DllImport("user32.dll")] public static extern bool SetForegroundWindow(IntPtr h);
  [DllImport("user32.dll")] public static extern IntPtr SendMessage(IntPtr h, uint m, IntPtr w, IntPtr l);
}
'@
$target = Get-Process -Id $TargetProcessId
if ($target.ProcessName -ne 'pcdnav_cli' -or $target.MainWindowHandle -eq 0) { throw '目标不是已打开窗口的点云程序。' }
$handle = $target.MainWindowHandle
New-Item -ItemType Directory -Path $OutputDir -Force | Out-Null
[VtkMouseCheck]::SetForegroundWindow($handle) | Out-Null
Start-Sleep -Milliseconds 300
function Save-View([string]$name) {
  $rect = New-Object VtkMouseCheck+Rect
  if (-not [VtkMouseCheck]::GetWindowRect($handle, [ref]$rect) -or $rect.Right -le $rect.Left -or $rect.Bottom -le $rect.Top) { throw '调试窗口已关闭或切换，请对当前窗口重新运行检查。' }
  $bitmap = New-Object System.Drawing.Bitmap(($rect.Right-$rect.Left),($rect.Bottom-$rect.Top))
  $graphics = [System.Drawing.Graphics]::FromImage($bitmap)
  try {
    $graphics.CopyFromScreen($rect.Left,$rect.Top,0,0,$bitmap.Size)
    $bitmap.Save((Join-Path $OutputDir "$name.png"))
  } finally { $graphics.Dispose(); $bitmap.Dispose() }
}
function Drag([uint32]$down,[uint32]$up,[int]$button,[int]$dx,[int]$dy) {
  [VtkMouseCheck]::SendMessage($handle,$down,[IntPtr]$button,[IntPtr](400*65536+600)) | Out-Null
  for ($i=1; $i -le 8; $i++) {
    $point = (400+[int]($dy*$i/8))*65536 + 600+[int]($dx*$i/8)
    [VtkMouseCheck]::SendMessage($handle,0x200,[IntPtr]$button,[IntPtr]$point) | Out-Null
  }
  [VtkMouseCheck]::SendMessage($handle,$up,[IntPtr]::Zero,[IntPtr]$point) | Out-Null
  Start-Sleep -Milliseconds 200
}
Save-View '00_before'
Drag 0x201 0x202 1 120 60
Save-View '01_rotate'
Drag 0x207 0x208 16 100 0
Save-View '02_pan'
Drag 0x204 0x205 2 0 100
Save-View '03_zoom'
$hashes = @(Get-ChildItem -LiteralPath $OutputDir -Filter '*.png' | Get-FileHash | Select-Object -ExpandProperty Hash -Unique)
if ($hashes.Count -lt 4) { throw '截图未体现全部视角变化，请检查鼠标事件。' }
Write-Output '旋转、平移、缩放截图已保存，需识图核对。'
