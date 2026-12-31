# physics_report.ps1'in testi, sahte satırlarla. Unreal ve derleme gerektirmez. Hata varsa çıkış kodu 1.
$ErrorActionPreference = 'Stop'
. "$PSScriptRoot\physics_report.ps1"

$script:failed = 0
function Assert-Equal($Actual, $Expected, [string]$What) {
    if ($Actual -ne $Expected) {
        $script:failed++
        Write-Host "[FAIL] $What`: $Actual, beklenen $Expected"
    }
}

# excess, en büyük gömülmenin sınırın kaç katı olduğu.
function New-Row([string]$Name, [string]$Motor, [double]$Ms, [double]$Excess, [string]$Role = '', [string]$Scene = 'S3') {
    [pscustomobject]@{ name = $Name; scene = $Scene; engine = $Motor; phase = 'back'; role = $Role; mean_ms = $Ms; finite = $true
        contacts = 10; fallen_bodies = 0; penetration_max_mm = 30 * $Excess; passed = $Excess -le 1 }
}

# Hiçbiri geçmiyor: iki oran da yazılır, ortalamaya hiçbiri girmez.
$picked = Select-Settings @((New-Row 'cheap' 'chaos' 3 21), (New-Row 'close' 'chaos' 7 11))
Assert-Equal $picked.cheapest.name 'cheap' 'en ucuz'
Assert-Equal $picked.best.name 'close' 'en az aşan'
$ratios = @(Get-Ratios @((New-Row 'ours' 'wimble' 0.5 0.5 'both'), (New-Row 'cheap' 'chaos' 3 21 'cheapest'), (New-Row 'close' 'chaos' 7 11 'best')))
Assert-Equal $ratios.Count 2 'oran sayısı'
Assert-Equal $ratios[0].ratio 6 'en ucuzun oranı'
Assert-Equal $ratios[1].ratio 14 'en az aşanın oranı'
$summary = @(Get-Summary $ratios)
Assert-Equal $summary.Count 1 'evre sayısı'
Assert-Equal $summary[0].scenes 0 'ortalamaya giren sahne'
Assert-Equal ($null -eq $summary[0].geometric_mean) $true 'ortalama yok'

# Aşımı en azına %10'dan yakın olanların en hızlısı.
$picked = Select-Settings @((New-Row 'slow' 'chaos' 8 5.0), (New-Row 'near' 'chaos' 6.9 5.4), (New-Row 'far' 'chaos' 6 6.2))
Assert-Equal $picked.best.name 'near' 'beraberlik'

# Geçen varken aşımın önemi yok, geçenlerin en hızlısı seçilir.
$picked = Select-Settings @((New-Row 'exact' 'chaos' 9 0.2), (New-Row 'quick' 'chaos' 5 0.9), (New-Row 'fails' 'chaos' 4 1.05))
Assert-Equal $picked.best.name 'quick' 'geçenlerin en hızlısı'
Assert-Equal $picked.cheapest.name 'fails' 'geçmese de en ucuz'

# Ölçülemeyen kayıt en ucuz sayılmaz.
$broken = New-Row 'broken' 'chaos' 1 0
$broken.finite = $false
$broken.passed = $false
Assert-Equal (Select-Settings @($broken, (New-Row 'whole' 'chaos' 4 3))).cheapest.name 'whole' 'ölçülemeyen kayıt'

# Ortalamaya yalnızca iki motorun da geçtiği sahne girer: S1. S2'de wimble, S3'te Chaos kalır.
$ratios = @(Get-Ratios @(
        (New-Row 'a' 'wimble' 1 0.5 'both' 'S1'), (New-Row 'b' 'chaos' 4 0.5 'best' 'S1'), (New-Row 'c' 'chaos' 2 3 'cheapest' 'S1')
        (New-Row 'd' 'wimble' 1 2 'both' 'S2'), (New-Row 'e' 'chaos' 9 0.5 'both' 'S2')
        (New-Row 'f' 'wimble' 1 0.5 'both' 'S3'), (New-Row 'g' 'chaos' 9 4 'both' 'S3')))
Assert-Equal $ratios.Count 4 'üç sahnenin oranları'
$summary = @(Get-Summary $ratios)
Assert-Equal $summary[0].scenes 1 'geçen sahne'
Assert-Equal ([Math]::Round($summary[0].geometric_mean, 6)) 4 'ortalama'

# Taramadaki ayarlar.
$cases = @(Get-Cases $false)
Assert-Equal $cases.Count (4 * (4 + 15 + 8)) 'ayar sayısı'
Assert-Equal @($cases | Group-Object name).Count $cases.Count 'ayrı adlar'
Assert-Equal @($cases | Where-Object { $_.name -eq 'S3-chaos-16-1-ccd2' -and $_.ccd -eq 2 -and -not $_.macd }).Count 1 'ccd ayarı'
Assert-Equal @($cases | Where-Object { $_.name -eq 'S4-chaos-8-0-macd' -and $_.ccd -eq 0 -and $_.macd }).Count 1 'macd ayarı'
Assert-Equal @(Get-Cases $true).Count 8 'kısa tarama'

if ($script:failed) { exit 1 }
Write-Host 'physics_report: geçti'
exit 0
