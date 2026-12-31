# run_physics.ps1'in ayar listesi, ayar seçimi ve özeti. Kendisi çalıştırılmaz, yalnızca fonksiyon tanımlar. Testi: Test-PhysicsReport.ps1

# Hakemin sınırları (bench/physics_judge/judge.h), yalnızca aşımı hesaplamak için.
$limits = [ordered]@{ penetration_p99_mm = 10; penetration_max_mm = 30; drift_max_mm = 10; joint_gap_p99_mm = 5
    joint_gap_max_mm = 30; median_speed_m_s = 0.02 }

function New-Case([string]$Scene, [string]$Motor, [int]$Level, [int]$Partition, [int]$Ccd, [bool]$Macd) {
    $name = "$Scene-$Motor-$Level"
    if ($Motor -eq 'chaos') { $name += "-$Partition" }
    if ($Ccd) { $name += "-ccd$Ccd" }
    if ($Macd) { $name += '-macd' }
    [pscustomobject]@{ name = $name; scene = $Scene; engine = $Motor; level = $Level; partition = $Partition; ccd = $Ccd; macd = $Macd }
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
        # Chaos'un ince uzuvları arazinin altına geçebiliyor. Bunu yineleme değil, hareketi gözeten seçenekler düzeltebilir.
        foreach ($partition in 0, 1) {
            foreach ($iterations in 8, 16) {
                New-Case $scene 'chaos' $iterations $partition 2 $false
                New-Case $scene 'chaos' $iterations $partition 0 $true
            }
        }
    }
}

# Sınırların en çok aşılanının kaç katı. Düşen gövde ya da ölçülemeyen kayıt her sınırdan kötüdür.
function Get-Excess($Row) {
    if (-not $Row.finite -or $Row.contacts -eq 0) { return 1e18 }
    if ($Row.fallen_bodies) { return 1e9 * $Row.fallen_bodies }
    $worst = 0.0
    foreach ($name in $limits.Keys) {
        if ($null -ne $Row.$name) { $worst = [Math]::Max($worst, $Row.$name / $limits[$name]) }
    }
    return $worst
}

# Bir sahnede bir motorun taramasından iki ayar. best: geçenlerin en hızlısı; geçen yoksa aşımı en azına %10'dan yakın
# olanların en hızlısı, çünkü aşımı tek turun en derin teması belirler ve o turdan tura oynar. cheapest: ölçülebilenlerin
# en hızlısı, sınırı ne kadar aşarsa aşsın.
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

# Son ölçümlerin satırlarından. role: best, cheapest ya da ikisi aynı ayarsa both. Chaos'un süresi bölü wimble'ınki,
# 1'den büyükse wimble hızlı.
function Get-Ratios($Finals) {
    foreach ($theirs in @($Finals | Where-Object { $_.engine -eq 'chaos' })) {
        $ours = @($Finals | Where-Object { $_.engine -eq 'wimble' -and $_.scene -eq $theirs.scene -and $_.phase -eq $theirs.phase })
        if (-not $ours.Count) { continue }
        [pscustomobject]@{ scene = $theirs.scene; phase = $theirs.phase; role = $theirs.role; ratio = $theirs.mean_ms / $ours[0].mean_ms
            both_passed = [bool]($ours[0].passed -and $theirs.passed); wimble = $ours[0].name; wimble_excess = Get-Excess $ours[0]
            chaos = $theirs.name; chaos_excess = Get-Excess $theirs }
    }
}

# Evre başına geometrik ortalama. Eşit kararlılıkta ölçülmemiş oran girmez, hiçbiri kalmazsa ortalama boştur.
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
