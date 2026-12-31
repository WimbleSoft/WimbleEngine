# The test of physics_report.ps1, with made-up rows. Needs neither Unreal nor a build. The exit code is 1 if there is an
# error.
$ErrorActionPreference = 'Stop'
. "$PSScriptRoot\physics_report.ps1"

$script:failed = 0
function Assert-Equal($Actual, $Expected, [string]$What) {
    if ($Actual -ne $Expected) {
        $script:failed++
        Write-Host "[FAIL] $What`: $Actual, expected $Expected"
    }
}

# excess is how many times the limit the largest overlap is.
function New-Row([string]$Name, [string]$Engine, [double]$Ms, [double]$Excess, [string]$Role = '', [string]$Scene = 'S3') {
    [pscustomobject]@{ name = $Name; scene = $Scene; engine = $Engine; phase = 'back'; role = $Role; mean_ms = $Ms; finite = $true
        contacts = 10; fallen_bodies = 0; penetration_max_mm = 30 * $Excess; passed = $Excess -le 1 }
}

# None passes: both ratios are written, neither enters the average.
$picked = Select-Settings @((New-Row 'cheap' 'chaos' 3 21), (New-Row 'close' 'chaos' 7 11))
Assert-Equal $picked.cheapest.name 'cheap' 'cheapest'
Assert-Equal $picked.best.name 'close' 'least excess'
$ratios = @(Get-Ratios @((New-Row 'ours' 'wimble' 0.5 0.5 'both'), (New-Row 'cheap' 'chaos' 3 21 'cheapest'), (New-Row 'close' 'chaos' 7 11 'best')))
Assert-Equal $ratios.Count 2 'ratio count'
Assert-Equal $ratios[0].ratio 6 'ratio of the cheapest'
Assert-Equal $ratios[1].ratio 14 'ratio of the least excess'
$summary = @(Get-Summary $ratios)
Assert-Equal $summary.Count 1 'phase count'
Assert-Equal $summary[0].scenes 0 'scenes in the mean'
Assert-Equal ($null -eq $summary[0].geometric_mean) $true 'no mean'

# The fastest of those whose excess is within 10% of the smallest.
$picked = Select-Settings @((New-Row 'slow' 'chaos' 8 5.0), (New-Row 'near' 'chaos' 6.9 5.4), (New-Row 'far' 'chaos' 6 6.2))
Assert-Equal $picked.best.name 'near' 'beraberlik'

# When some pass, the excess does not matter: the fastest of the passing ones is chosen.
$picked = Select-Settings @((New-Row 'exact' 'chaos' 9 0.2), (New-Row 'quick' 'chaos' 5 0.9), (New-Row 'fails' 'chaos' 4 1.05))
Assert-Equal $picked.best.name 'quick' 'fastest of the passing'
Assert-Equal $picked.cheapest.name 'fails' 'cheapest even if it fails'

# A record that cannot be measured does not count as the cheapest.
$broken = New-Row 'broken' 'chaos' 1 0
$broken.finite = $false
$broken.passed = $false
Assert-Equal (Select-Settings @($broken, (New-Row 'whole' 'chaos' 4 3))).cheapest.name 'whole' 'record that cannot be measured'

# Only a scene both engines pass enters the average: S1. In S2 wimble fails, in S3 Chaos.
$ratios = @(Get-Ratios @(
        (New-Row 'a' 'wimble' 1 0.5 'both' 'S1'), (New-Row 'b' 'chaos' 4 0.5 'best' 'S1'), (New-Row 'c' 'chaos' 2 3 'cheapest' 'S1')
        (New-Row 'd' 'wimble' 1 2 'both' 'S2'), (New-Row 'e' 'chaos' 9 0.5 'both' 'S2')
        (New-Row 'f' 'wimble' 1 0.5 'both' 'S3'), (New-Row 'g' 'chaos' 9 4 'both' 'S3')))
Assert-Equal $ratios.Count 4 'ratios of the three scenes'
$summary = @(Get-Summary $ratios)
Assert-Equal $summary[0].scenes 1 'passing scene'
Assert-Equal ([Math]::Round($summary[0].geometric_mean, 6)) 4 'ortalama'

# The settings in the sweep.
$cases = @(Get-Cases $false)
Assert-Equal $cases.Count (4 * (4 + 15 + 8)) 'setting count'
Assert-Equal @($cases | Group-Object name).Count $cases.Count 'distinct names'
Assert-Equal @($cases | Where-Object { $_.name -eq 'S3-chaos-16-1-ccd2' -and $_.ccd -eq 2 -and -not $_.macd }).Count 1 'ccd setting'
Assert-Equal @($cases | Where-Object { $_.name -eq 'S4-chaos-8-0-macd' -and $_.ccd -eq 0 -and $_.macd }).Count 1 'macd setting'
Assert-Equal @(Get-Cases $true).Count 8 'short sweep'

if ($script:failed) { exit 1 }
Write-Host 'physics_report: passed'
exit 0
