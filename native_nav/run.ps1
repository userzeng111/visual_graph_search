param(
    [switch]$Check,
    [Parameter(ValueFromRemainingArguments = $true)]
    [string[]]$CliArgs
)
$ErrorActionPreference = 'Stop'
[Console]::OutputEncoding = [System.Text.UTF8Encoding]::new($false)
$pclPath = if ($env:PCDNAV_PCL_ROOT) { $env:PCDNAV_PCL_ROOT } else { 'D:\DevTools\PCL 1.12.1' }
$env:PATH = "$pclPath\bin;$pclPath\3rdParty\VTK\bin;$pclPath\3rdParty\Boost\bin;" + $env:PATH
if ($Check) {
    & ctest --test-dir (Join-Path $PSScriptRoot 'build') -C Release --output-on-failure
} else {
    $program = Join-Path $PSScriptRoot 'build/bin/Release/pcdnav_cli.exe'
    if (-not (Test-Path -LiteralPath $program)) { throw '请先构建 native_nav 的 Release 版本。' }
    & $program @CliArgs
}
exit $LASTEXITCODE
