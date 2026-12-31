# The setting list, setting selection and summary of run_physics.ps1. Not run on its own, it only defines functions. Its
# test: Test-PhysicsReport.ps1

# The judge's limits (bench/physics_judge/judge.h), only for computing the excess.
$limits = [ordered]@{ penetration_p99_mm = 10; penetration_max_mm = 30; drift_max_mm = 10; joint_gap_p99_mm = 5
    joint_gap_max_mm = 30; median_speed_m_s = 0.02 }

function New-Case([string]$Scene, [string]$Engine, [int]$Level, [int]$Partition, [int]$Ccd, [bool]$Macd) {
    $name = "$Scene-$Engine-$Level"
    if ($Engine -eq 'chaos') { $name += "-$Partition" }
    if ($Ccd) { $name += "-ccd$Ccd" }
    if ($Macd) { $name += '-macd' }
    [pscustomobject]@{ name = $name; scene = $Scene; engine = $Engine; level = $Level; partition = $Partition; ccd = $Ccd; macd = $Macd }
}

function Get-Cases([bool]$Short) {
    foreach ($scene in 'S1', 'S2', 'S3', 'S4') {
        if ($Short) {
            New-Case $scene 'wimble' 4 0 0 $false
            New-Case $scene 'chaos' 8 0 0 $false
            continue
        }
        foreach ($substeps in 2, 4, 6, 8) { New-Case $scene 'wimble' $substeps 0 0 $false }
        foreach ($partition in 0, 1, 2) {
            foreach ($iterations in 4, 8, 12, 16, 24) { New-Case $scene 'chaos' $iterations $partition 0 $false }
        }
        # Chaos's thin limbs can end up under the terrain. The options that take motion into account can fix this,
        # iterations cannot.
        foreach ($partition in 0, 1) {
            foreach ($iterations in 8, 16) {
                New-Case $scene 'chaos' $iterations $partition 2 $false
                New-Case $scene 'chaos' $iterations $partition 0 $true
            }
        }
    }
}

# How many times over the most exceeded limit is. A fallen body or a record that cannot be measured is worse than any
# limit.
function Get-Excess($Row) {
    if (-not $Row.finite -or $Row.contacts -eq 0) { return 1e18 }
    if ($Row.fallen_bodies) { return 1e9 * $Row.fallen_bodies }
    $worst = 0.0
    foreach ($name in $limits.Keys) {
        if ($null -ne $Row.$name) { $worst = [Math]::Max($worst, $Row.$name / $limits[$name]) }
    }
    return $worst
}

# Two settings from one engine's sweep in one scene. best: the fastest of the passing ones; if none passes, the fastest
# of those whose excess is within 10% of the smallest, because the excess is set by the single deepest contact of one
# round and that varies from round to round. cheapest: the fastest of those that can be measured, no matter how far it
# exceeds the limit.
function Select-Settings($Rows) {
    $rated = @($Rows | ForEach-Object { [pscustomobject]@{ row = $_; excess = Get-Excess $_ } })
    $least = ($rated | Measure-Object excess -Minimum).Minimum
    $good = @($rated | Where-Object { $_.row.passed })
    if (-not $good.Count) { $good = @($rated | Where-Object { $_.excess -le 1.1 * $least }) }
    $measured = @($rated | Where-Object { $_.excess -lt 1e18 })
    if (-not $measured.Count) { $measured = $rated }
    $byTime = @{ Expression = { $_.row.mean_ms } }, @{ Expression = { $_.row.name } }
    [pscustomobject]@{
        best = @($good | Sort-Object $byTime)[0].row
        cheapest = @($measured | Sort-Object $byTime)[0].row
    }
}

# From the rows of the final measurements. role: best, cheapest, or both when the two are the same setting. Chaos's time
# divided by wimble's, wimble is faster if it is above 1.
function Get-Ratios($Finals) {
    foreach ($theirs in @($Finals | Where-Object { $_.engine -eq 'chaos' })) {
        $ours = @($Finals | Where-Object { $_.engine -eq 'wimble' -and $_.scene -eq $theirs.scene -and $_.phase -eq $theirs.phase })
        if (-not $ours.Count) { continue }
        [pscustomobject]@{ scene = $theirs.scene; phase = $theirs.phase; role = $theirs.role; ratio = $theirs.mean_ms / $ours[0].mean_ms
            both_passed = [bool]($ours[0].passed -and $theirs.passed); wimble = $ours[0].name; wimble_excess = Get-Excess $ours[0]
            chaos = $theirs.name; chaos_excess = Get-Excess $theirs }
    }
}

# Geometric mean per phase. A ratio not measured at equal stability is left out, if none remains the mean is empty.
function Get-Summary($Ratios) {
    foreach ($group in @($Ratios | Group-Object phase)) {
        $fair = @($group.Group | Where-Object { $_.both_passed -and $_.role -ne 'cheapest' })
        $mean = $null
        if ($fair.Count) {
            $sum = 0.0
            foreach ($row in $fair) { $sum += [Math]::Log($row.ratio) }
            $mean = [Math]::Exp($sum / $fair.Count)
        }
        [pscustomobject]@{ phase = $group.Name; geometric_mean = $mean; scenes = $fair.Count }
    }
}
