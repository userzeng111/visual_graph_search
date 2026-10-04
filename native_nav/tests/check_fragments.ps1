param(
    [string]$Cli = (Join-Path $PSScriptRoot '../build/bin/Release/pcdnav_cli.exe'),
    [string]$OutputDirectory = (Join-Path $PSScriptRoot ('../validation/fragments_' + (Get-Date -Format 'yyyyMMdd_HHmmss'))),
    [ValidateSet('legacy','enabled','disabled')][string]$FragmentFilterMode = 'enabled',
    [string]$RunName = 'candidate',
    [string[]]$MapIds = @('park','garden'),
    [string[]]$BackendNames = @('local','grid_map','csf'),
    [int]$Threads = 1,
    [switch]$SkipParkSavedRoi,
    [switch]$SkipFullMaps
)
$ErrorActionPreference = 'Stop'
[Console]::OutputEncoding = [System.Text.UTF8Encoding]::new($false)

$root = (Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
$Cli = (Resolve-Path -LiteralPath $Cli).Path
$OutputDirectory = [System.IO.Path]::GetFullPath($OutputDirectory)
if (Test-Path -LiteralPath $OutputDirectory) { throw "输出目录已存在，为避免覆盖而停止：$OutputDirectory" }

$pclRoot = if ($env:PCDNAV_PCL_ROOT) { $env:PCDNAV_PCL_ROOT } else { 'D:\DevTools\PCL 1.12.1' }
$pathKeys = @($env:Path)
$env:Path = @(
    (Join-Path $pclRoot 'bin'),
    (Join-Path $pclRoot '3rdParty/VTK/bin'),
    (Join-Path $pclRoot '3rdParty/Boost/bin'),
    (Join-Path $pclRoot '3rdParty/OpenNI2/Redist'),
    $pathKeys
) -join ';'

$maps = @(
    [pscustomobject]@{
        Id = 'park'; Pcd = (Join-Path $root 'PCD/maps/lio_park_GlobalMap.pcd')
        Route = @('--start','110.85097733,263.4821655,0','--via','114.55097733,263.4821655',
            '--goal','118.25097733,263.4821655,0')
    },
    [pscustomobject]@{
        Id = 'garden'; Pcd = (Join-Path $root 'PCD/maps/lio_garden_GlobalMap.pcd')
        Route = @('--start','77.85074159221878,-5.446313140108089','--via','73.28703253543293,-0.41529691111753664',
            '--via','67.14963070044503,-1.5158317112092163','--via','26.70572630065317,-32.488025370932206',
            '--goal','14.588291908497624,-24.46984325597853')
    }
)
$backends = $BackendNames
$cases = [System.Collections.Generic.List[object]]::new()
$cliHash = (Get-FileHash -Algorithm SHA256 -LiteralPath $Cli).Hash
$vehicleArgs = @('--vehicle','2,1,1.5,0.5','--safety-margin','0.2','--wheelbase','1.5',
    '--min-turn-radius','4','--planner','hybrid')

function Invoke-Case($Map, [string]$Backend, [string]$Name, [string]$Inlier,
    [string]$Classification, [string[]]$ExtraArgs, [bool]$Plan) {
    $caseDir = Join-Path $OutputDirectory "$Name/$($Map.Id)_$Backend"
    $exportDir = Join-Path $caseDir 'export'
    New-Item -ItemType Directory -Path $exportDir -Force | Out-Null
    $cliArguments = @('--pcd',$Map.Pcd,'--export-dir',$exportDir,'--ground-backend',$Backend,
        '--resolution','0.2','--voxel','0','--noise-radius','0.35','--noise-min-neighbors','3',
        '--ground-voxel','6','--ground-inlier',
        $Inlier,'--ground-classify',$Classification,'--support-radius','0.35',
        '--min-points','1','--threads',"$Threads",'--post-noise-radius','0.35',
        '--post-noise-min-neighbors','3')
    if ($Backend -eq 'grid_map') { $cliArguments += @('--grid-cluster-tolerance','0.15','--grid-min-cluster-points','2') }
    if ($Backend -eq 'csf') { $cliArguments += @('--csf-resolution','0.5','--csf-threshold','0.12','--csf-rigidness','2','--csf-iterations','500') }
    if ($FragmentFilterMode -eq 'disabled') { $cliArguments += '--no-fragment-filter' }
    if ($Plan) { $cliArguments += $vehicleArgs; $cliArguments += $Map.Route } else { $cliArguments += '--costmap-only' }
    $cliArguments += $ExtraArgs

    $command = [pscustomobject]@{
        executable = $Cli; executable_sha256 = $cliHash; args = $cliArguments
        pcd = $Map.Pcd; pcd_sha256 = (Get-FileHash -Algorithm SHA256 -LiteralPath $Map.Pcd).Hash
        backend = $Backend; inlier = $Inlier; classification = $Classification
        vehicle = if ($Plan) { '2x1x1.5m; headroom 0.5m; safety 0.2m; wheelbase 1.5m; turn radius 4m; reverse off' } else { $null }
    }
    $command | ConvertTo-Json -Depth 5 | Set-Content -Encoding utf8 (Join-Path $caseDir 'command.json')
    $stdout = Join-Path $caseDir 'stdout.log'; $stderr = Join-Path $caseDir 'stderr.log'
    $process = Start-Process -FilePath $Cli -ArgumentList $cliArguments -WorkingDirectory $root -NoNewWindow -Wait -PassThru `
        -RedirectStandardOutput $stdout -RedirectStandardError $stderr
    if (($Plan -and $process.ExitCode -notin @(0,3)) -or (-not $Plan -and $process.ExitCode -ne 0)) {
        throw "$Name/$($Map.Id)/$Backend 退出码 $($process.ExitCode)，日志：$caseDir"
    }
    $metaPath = Join-Path $exportDir 'meta.json'
    if (-not (Test-Path -LiteralPath $metaPath)) { throw "缺少meta.json：$caseDir" }
    $meta = Get-Content -Raw -Encoding utf8 $metaPath | ConvertFrom-Json
    $pathResult = $null
    $pathFile = Join-Path $exportDir 'path.json'
    if (Test-Path -LiteralPath $pathFile) { $pathResult = Get-Content -Raw -Encoding utf8 $pathFile | ConvertFrom-Json }
    if ($Plan -and -not $pathResult) { throw "规划运行缺少path.json：$caseDir" }
    $cases.Add([pscustomobject]@{
        name = $Name; map = $Map.Id; backend = $Backend; exit_code = $process.ExitCode
        export_dir = $exportDir; filtered = $meta.filtered_points; ground = $meta.ground_points
        non_ground = $meta.obstacle_points; rejected = $meta.post_noise_rejected_points
        fragment_candidate_attempts = $meta.fragment_candidate_attempts; fragment_rejected = $meta.fragment_rejected_points
        post_noise_ms = $meta.post_noise_ms
        occupied = $meta.occupied_cells; pending = $meta.pending_cells
        ground_inlier = $meta.ground_inlier_threshold; ground_classify = $meta.ground_classification_threshold
        geometry = [pscustomobject]@{ rows=$meta.rows; cols=$meta.cols; resolution=$meta.resolution; origin_x=$meta.origin_x; origin_y=$meta.origin_y }
        route = if ($pathResult) { $pathResult } else { $null }
    })
    Write-Host "$Name/$($Map.Id)/$Backend exit=$($process.ExitCode) postNoiseMs=$($meta.post_noise_ms) fragmentRejected=$($meta.fragment_rejected_points) ground=$($meta.ground_points) nonGround=$($meta.obstacle_points) rejected=$($meta.post_noise_rejected_points) pending=$($meta.pending_cells)"
}

New-Item -ItemType Directory -Path $OutputDirectory | Out-Null
if (-not $SkipFullMaps) {
    foreach ($map in $maps | Where-Object { $MapIds -contains $_.Id }) {
        if (-not (Test-Path -LiteralPath $map.Pcd)) { throw "缺少点云：$($map.Pcd)" }
        foreach ($backend in $backends) {
            Invoke-Case $map $backend $RunName '0.12' '0.06' @() $true
        }
    }
}
if (-not $SkipParkSavedRoi -and $MapIds -contains 'park') {
    foreach ($backend in $backends) {
        Invoke-Case $maps[0] $backend ($RunName + '_park_saved_roi') '0.12' '0.1' @('--roi','110,248,122,268') $false
    }
}

$manifest = [pscustomobject]@{
    cli = $Cli; cli_sha256 = $cliHash; pcd_maps = @($maps | ForEach-Object { [pscustomobject]@{ id=$_.Id; sha256=(Get-FileHash -Algorithm SHA256 -LiteralPath $_.Pcd).Hash } })
    run_name = $RunName; fragment_filter_mode = $FragmentFilterMode
    common_parameters = [pscustomobject]@{ resolution=0.2; voxel=0; noise_radius=0.35; noise_min_neighbors=3; post_noise_radius=0.35; post_noise_min_neighbors=3; min_points_per_cell=1; threads=$Threads }
    skip_full_maps = [bool]$SkipFullMaps
    default = [pscustomobject]@{ ground_inlier=0.12; ground_classify=0.06 }
    park_saved_roi = [pscustomobject]@{ roi='110,248,122,268'; ground_inlier=0.12; ground_classify=0.1 }
    route_vehicle = [pscustomobject]@{ length=2; width=1; height=1.5; headroom=0.5; safety_margin=0.2; wheelbase=1.5; min_turn_radius=4; reverse=$false; planner='hybrid' }
    cases = $cases
}
$manifest | ConvertTo-Json -Depth 9 | Set-Content -Encoding utf8 (Join-Path $OutputDirectory 'summary.json')
Write-Host "对照运行完成：$OutputDirectory"
