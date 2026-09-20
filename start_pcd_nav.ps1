param([switch]$Build, [switch]$Check)
$ErrorActionPreference = 'Stop'
[Console]::OutputEncoding = [System.Text.UTF8Encoding]::new($false)
Push-Location $PSScriptRoot
try {
    $cli = Join-Path $PSScriptRoot 'native_nav/build/bin/Release/pcdnav_cli.exe'
    if ($Build -or -not (Test-Path -LiteralPath $cli)) {
        $pclRoot = if ($env:PCDNAV_PCL_ROOT) { $env:PCDNAV_PCL_ROOT } else { 'D:/DevTools/PCL 1.12.1' }
        & cmake -S native_nav -B native_nav/build -G 'Visual Studio 17 2022' -A x64 "-DPCL_ROOT=$pclRoot"
        if ($LASTEXITCODE -ne 0) { throw 'C++构建配置失败' }
        & cmake --build native_nav/build --config Release -j 4
        if ($LASTEXITCODE -ne 0) { throw 'C++构建失败' }
    }
    if ($Check) {
        & ./native_nav/run.ps1 -Check
        if ($LASTEXITCODE -ne 0) { throw '原生回归验证失败' }
        & node electron_app/test_map_state.js
        if ($LASTEXITCODE -ne 0) { throw '主窗口地图状态验证失败' }
        & node electron_app/test_vtk_ipc.js
        if ($LASTEXITCODE -ne 0) { throw '主窗口VTK通信验证失败' }
        return
    }
    $electronPaths = @($env:PCDNAV_ELECTRON,
        (Join-Path $PSScriptRoot 'electron_app/node_modules/electron/dist/electron.exe'),
        'D:/DevTools/electron/node_modules/electron/dist/electron.exe')
    $electronExe = $electronPaths | Where-Object { $_ -and (Test-Path -LiteralPath $_) } | Select-Object -First 1
    if (-not $electronExe) { throw '未找到Electron，请设置PCDNAV_ELECTRON为electron.exe绝对路径' }
    Start-Process -FilePath $electronExe -ArgumentList ('"' + (Join-Path $PSScriptRoot 'electron_app') + '"') -WorkingDirectory $PSScriptRoot -WindowStyle Hidden | Out-Null
} finally {
    Pop-Location
}
