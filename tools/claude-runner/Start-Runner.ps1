#Requires -Version 5.1
<#
.SYNOPSIS
  .claude-runner\inbox klasörüne bırakılan işleri sırayla `claude -p` ile çalıştırır.
.DESCRIPTION
  Install-Runner.ps1 kurulduysa oturum açılınca arka planda başlar. Elle başlatmak için
  ANTHROPIC_API_KEY'in tanımlı olduğu bir PowerShell penceresi gerekir.
  Yalnızca `claude -p` çalıştırır; iş dosyası komut ya da ek CLI seçeneği veremez.
  İş biçimi README.md dosyasında. Durdurmak için Ctrl+C.
#>
[CmdletBinding()]
param(
    # Son 31 günde harcanabilecek toplam üst sınır. Yeniden başlatmak sıfırlamaz.
    [ValidateRange(0.01, 200)][double]$TotalBudgetUsd = 180,
    # Tek bir işin isteyebileceği en yüksek sınır.
    [ValidateRange(0.01, 200)][double]$MaxJobBudgetUsd = 10,
    [string]$ClaudePath,
    [string]$QueueRoot,
    # Kuyruk boşalınca çık (testler için).
    [switch]$ExitWhenEmpty
)

Set-StrictMode -Version 2.0
$ErrorActionPreference = 'Stop'
$inv = [Globalization.CultureInfo]::InvariantCulture
$utf8 = New-Object Text.UTF8Encoding($false)

$repo = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).ProviderPath
if (-not $QueueRoot) { $QueueRoot = Join-Path $repo '.claude-runner' }

if ([string]::IsNullOrWhiteSpace($env:ANTHROPIC_API_KEY)) {
    throw 'Bu pencerede ANTHROPIC_API_KEY tanımlı değil. Anahtarı tanımladığın pencerede başlat.'
}
if ($env:ANTHROPIC_AUTH_TOKEN) {
    throw 'ANTHROPIC_AUTH_TOKEN tanımlı ve API anahtarının önüne geçer. Kaldırıp yeniden dene.'
}
if (-not $ClaudePath) {
    $ClaudePath = (Get-Command claude.exe -CommandType Application | Select-Object -First 1).Source
}

# Anahtar tanımlı olsa da CLI başka bir oturumu kullanabilir (masaüstü uygulamasının içinde böyle oluyor).
$auth = $null
try { $auth = ((& $ClaudePath auth status) -join "`n") | ConvertFrom-Json } catch { }
$method = if ($auth -and $auth.PSObject.Properties['authMethod']) { $auth.authMethod } else { 'bilinmiyor' }
if ($method -ne 'api_key') {
    throw "Claude CLI API anahtarını kullanmıyor (authMethod: $method). İşler krediden düşmezdi. Ayrı bir PowerShell penceresinde başlat."
}

$inbox = Join-Path $QueueRoot 'inbox'
$running = Join-Path $QueueRoot 'running'
$finished = Join-Path $QueueRoot 'finished'
$results = Join-Path $QueueRoot 'results'
$inbox, $running, $finished, $results | ForEach-Object { [void][IO.Directory]::CreateDirectory($_) }

function Write-JsonFile([string]$Path, $Value) {
    # Okuyan taraf yarım dosya görmesin.
    $text = $Value | ConvertTo-Json -Depth 20
    $tmp = "$Path.tmp"
    [IO.File]::WriteAllText($tmp, $text, $utf8)
    Move-Item -LiteralPath $tmp -Destination $Path -Force
}

function Hide-Key([string]$Text) {
    if (-not $Text) { return '' }
    return $Text.Replace($env:ANTHROPIC_API_KEY, '[GIZLI]').Replace($env:ANTHROPIC_API_KEY.Trim(), '[GIZLI]')
}

function Get-Field($Object, [string]$Name) {
    if ($null -eq $Object) { return $null }
    $p = $Object.PSObject.Properties[$Name]
    if ($p) { return $p.Value }
    return $null
}

function Get-Now { return [DateTimeOffset]::UtcNow.ToUnixTimeSeconds() }

# Harcama kaydı diskte durur ki sınır yeniden başlatınca sıfırlanmasın.
# 31 günlük pencere, fatura dönemi hangi gün başlarsa başlasın tek dönemde sınırın aşılmasını önler.
function Read-Ledger {
    if (-not (Test-Path -LiteralPath $ledgerPath)) { return }
    $since = (Get-Now) - 31 * 86400
    ([IO.File]::ReadAllText($ledgerPath, $utf8) | ConvertFrom-Json).entries | Where-Object { $_.at -gt $since }
}

function Set-Spend([string]$Key, [double]$Usd) {
    $entries = @(@($script:ledger) | Where-Object { $_ -and $_.key -ne $Key })
    $script:ledger = @($entries + [pscustomobject]@{ key = $Key; at = (Get-Now); usd = $Usd })
    Write-JsonFile $ledgerPath @{ entries = $script:ledger }
}

function Get-Spent {
    $since = (Get-Now) - 31 * 86400
    $sum = 0.0
    foreach ($e in @($script:ledger)) { if ($e -and $e.at -gt $since) { $sum += [double]$e.usd } }
    return $sum
}

function Write-Status([string]$State, $JobId) {
    $script:lastStatus = Get-Date
    Write-JsonFile (Join-Path $QueueRoot 'status.json') ([ordered]@{
        state = $State; job = $JobId; pid = $PID; updatedAt = (Get-Date).ToString('o')
        spentUsd = [Math]::Round((Get-Spent), 4); totalBudgetUsd = $TotalBudgetUsd
    })
}

function Read-Job([string]$Path) {
    $job = [IO.File]::ReadAllText($Path, $utf8) | ConvertFrom-Json
    if ($job -isnot [Management.Automation.PSCustomObject]) { throw 'İş tek bir JSON nesnesi olmalı.' }
    $allowed = 'prompt', 'maxBudgetUsd', 'mode', 'model', 'timeoutMinutes'
    foreach ($p in $job.PSObject.Properties) {
        if ($allowed -cnotcontains $p.Name) { throw "Bilinmeyen alan: $($p.Name)" }
    }
    $prompt = Get-Field $job 'prompt'
    if ($prompt -isnot [string] -or [string]::IsNullOrWhiteSpace($prompt)) { throw 'prompt boş olamaz.' }

    $rawBudget = Get-Field $job 'maxBudgetUsd'
    if ($null -eq $rawBudget -or $rawBudget -is [string] -or $rawBudget -is [bool]) { throw 'maxBudgetUsd sayı olmalı.' }
    $budget = [double]$rawBudget
    if (-not ($budget -ge 0.01 -and $budget -le $MaxJobBudgetUsd)) { throw "maxBudgetUsd 0.01 ile $MaxJobBudgetUsd arasında olmalı." }

    $mode = Get-Field $job 'mode'
    if ($null -eq $mode) { $mode = 'read' }
    if ('read', 'edit' -cnotcontains $mode) { throw 'mode "read" ya da "edit" olmalı.' }

    $model = Get-Field $job 'model'
    if ($null -ne $model -and "$model" -cnotmatch '\A[A-Za-z0-9][A-Za-z0-9.\-]*\z') { throw 'model geçersiz.' }

    $timeout = Get-Field $job 'timeoutMinutes'
    if ($null -eq $timeout) { $timeout = 60 }
    $timeout = [double]$timeout
    if (-not ($timeout -gt 0 -and $timeout -le 480)) { throw 'timeoutMinutes 0 ile 480 arasında olmalı.' }

    return [pscustomobject]@{ prompt = $prompt; budget = $budget; mode = $mode; model = $model; timeout = $timeout }
}

function Get-CliArguments($Job) {
    # Kullanıcı ayarları, eklentiler ve MCP yüklenmez: hem izinler hem token kullanımı öngörülebilir kalır.
    $list = @('-p', '--output-format', 'json',
        '--max-budget-usd', $Job.budget.ToString('0.####', $inv),
        '--setting-sources', 'project', '--strict-mcp-config', '--no-chrome',
        '--permission-prompts', 'none')
    if ($Job.mode -eq 'edit') {
        # İşler çalıştırıcıyı ya da kuyruğu değiştiremez.
        $root = '//' + $repo.Substring(0, 1).ToLowerInvariant() + $repo.Substring(2).Replace('\', '/')
        $list += @('--permission-mode', 'acceptEdits', '--tools', 'Read,Glob,Grep,Edit,Write',
            '--disallowedTools', "Edit($root/tools/claude-runner/**),Edit($root/.claude-runner/**)")
    } else {
        $list += @('--permission-mode', 'dontAsk', '--tools', 'Read,Glob,Grep')
    }
    if ($Job.model) { $list += @('--model', $Job.model) }
    return ($list | ForEach-Object { '"' + $_ + '"' }) -join ' '
}

function Stop-Tree($Process) {
    if (-not $Process.HasExited) {
        try { & "$env:SystemRoot\System32\taskkill.exe" /T /F /PID $Process.Id | Out-Null } catch { }
        [void]$Process.WaitForExit(10000)
    }
}

function Invoke-Job($Job, [string]$Id) {
    $psi = New-Object Diagnostics.ProcessStartInfo
    $psi.FileName = $ClaudePath
    $psi.Arguments = Get-CliArguments $Job
    $psi.WorkingDirectory = $repo
    $psi.UseShellExecute = $false
    $psi.RedirectStandardInput = $true
    $psi.RedirectStandardOutput = $true
    $psi.RedirectStandardError = $true
    $psi.StandardOutputEncoding = $utf8
    $psi.StandardErrorEncoding = $utf8

    $process = [Diagnostics.Process]::Start($psi)
    $timedOut = $false
    try {
        $out = $process.StandardOutput.ReadToEndAsync()
        $err = $process.StandardError.ReadToEndAsync()
        try {
            $bytes = $utf8.GetBytes($Job.prompt)
            $process.StandardInput.BaseStream.Write($bytes, 0, $bytes.Length)
            $process.StandardInput.Close()
        } catch [IO.IOException] { } # CLI erken kapandı; hata çıktısı aşağıda okunur.

        $deadline = (Get-Date).AddMinutes($Job.timeout)
        while (-not $process.WaitForExit(5000)) {
            Write-Status 'running' $Id
            if ((Get-Date) -gt $deadline) { $timedOut = $true; Stop-Tree $process; break }
        }
        [void][Threading.Tasks.Task]::WaitAll(@($out, $err), 10000)
        return [pscustomobject]@{
            exitCode = $process.ExitCode; timedOut = $timedOut
            stdout = $(if ($out.IsCompleted) { Hide-Key $out.Result } else { '' })
            stderr = $(if ($err.IsCompleted) { Hide-Key $err.Result } else { '' })
        }
    } finally {
        # Ctrl+C de buradan geçer; arkada para harcayan süreç kalmasın.
        Stop-Tree $process
        $process.Dispose()
    }
}

function ConvertFrom-CliOutput([string]$Text) {
    try {
        $parsed = $Text | ConvertFrom-Json
        return @($parsed | Where-Object { (Get-Field $_ 'type') -eq 'result' }) | Select-Object -Last 1
    } catch { return $null }
}

function Complete-Job([string]$Path, [string]$Id, $Result) {
    # Dosya adı geçersizse kimlik de güvenilmez; sonuç yine de okunabilsin diye temizlenir.
    $safe = $Id -replace '[^A-Za-z0-9\-]', '_'
    $target = Join-Path $results "$safe.json"
    if (Test-Path -LiteralPath $target) {
        $safe = '{0}-{1}' -f $safe, (Get-Date -Format 'yyyyMMddHHmmssfff')
        $target = Join-Path $results "$safe.json"
    }
    Write-JsonFile $target $Result
    Move-Item -LiteralPath $Path -Destination (Join-Path $finished "$safe.json") -Force
}

$ledgerPath = Join-Path $QueueRoot 'spend.json'
$script:ledger = @()
$script:lastStatus = [DateTime]::MinValue
try {
    $lock = [IO.File]::Open((Join-Path $QueueRoot 'runner.lock'), 'OpenOrCreate', 'ReadWrite', 'None')
} catch [IO.IOException] {
    throw 'Çalıştırıcı zaten açık.'
}

try {
    # Kayıt okunamazsa sınır da bilinmez, o yüzden hata verip dur.
    $script:ledger = @(Read-Ledger)

    # Yarım kalan iş yeniden denenmez: ne kadar harcadığı ve neyi değiştirdiği bilinmiyor.
    foreach ($old in @(Get-ChildItem -LiteralPath $running -Filter '*.json' -File)) {
        Complete-Job $old.FullName $old.BaseName ([ordered]@{
            id = $old.BaseName; state = 'failed'; error = 'Çalıştırıcı iş bitmeden kapandı.'; costUsd = $null })
    }

    Write-Host "Hazır. İşler bekleniyor: $inbox"
    Write-Host ('31 günlük sınır: {0} $. Durdurmak için Ctrl+C.' -f $TotalBudgetUsd.ToString($inv))

    while ($true) {
        # Henüz yazılmakta olan dosyayı alma.
        $next = Get-ChildItem -LiteralPath $inbox -Filter '*.json' -File |
            Where-Object { $_.Extension -eq '.json' -and $_.LastWriteTime -lt (Get-Date).AddSeconds(-2) } |
            Sort-Object Name | Select-Object -First 1

        if (-not $next) {
            if ($script:lastStatus -lt (Get-Date).AddSeconds(-30)) { Write-Status 'idle' $null }
            if ($ExitWhenEmpty -and -not (Get-ChildItem -LiteralPath $inbox -Filter '*.json' -File)) { break }
            Start-Sleep -Seconds 2
            continue
        }

        $id = $next.BaseName
        $path = $next.FullName
        $job = $null
        try {
            if ($id -cnotmatch '\A[a-z0-9][a-z0-9\-]{0,63}\z') { throw 'Dosya adı yalnızca küçük harf, rakam ve tire içerebilir.' }
            if (Test-Path -LiteralPath (Join-Path $results "$id.json")) { throw 'Bu kimlikle bir sonuç zaten var.' }
            $job = Read-Job $path
            $left = $TotalBudgetUsd - (Get-Spent)
            if ($job.budget -gt $left) { throw ('31 günlük sınırda {0:0.00} $ kaldı, iş {1:0.00} $ istiyor.' -f $left, $job.budget) }
        } catch {
            Write-Host "[$id] reddedildi: $($_.Exception.Message)"
            Complete-Job $path $id ([ordered]@{ id = $id; state = 'rejected'; error = $_.Exception.Message; costUsd = 0 })
            continue
        }

        $active = Join-Path $running $next.Name
        Move-Item -LiteralPath $path -Destination $active
        $started = Get-Date
        # Önce tam bütçeyi yaz: bilgisayar iş ortasında kapanırsa harcama eksik sayılmasın.
        $spendKey = '{0}@{1}' -f $id, $started.ToString('yyyyMMddHHmmss')
        Set-Spend $spendKey $job.budget
        Write-Status 'running' $id
        Write-Host ('[{0}] başladı ({1}, en çok {2} $)' -f $id, $job.mode, $job.budget.ToString($inv))

        $run = $null; $failure = $null
        try { $run = Invoke-Job $job $id } catch { $failure = Hide-Key $_.Exception.Message }

        $cli = $null
        if ($run) { $cli = ConvertFrom-CliOutput $run.stdout }
        $cost = Get-Field $cli 'total_cost_usd'
        # Maliyet bilinmiyorsa kayıt tam bütçede kalır.
        if ($null -ne $cost) { Set-Spend $spendKey ([double]$cost) }
        $script:lastStatus = [DateTime]::MinValue

        $subtype = Get-Field $cli 'subtype'
        $ok = $run -and $cli -and -not $run.timedOut -and $run.exitCode -eq 0 -and
            -not (Get-Field $cli 'is_error') -and $subtype -eq 'success'
        if (-not $ok -and -not $failure) {
            if ($run.timedOut) { $failure = 'Süre doldu.' }
            elseif (-not $cli) { $failure = 'CLI çıktısı okunamadı.' }
            else { $failure = "CLI hatası: $subtype" }
        }

        Complete-Job $active $id ([ordered]@{
            id = $id
            state = $(if ($ok) { 'done' } else { 'failed' })
            error = $failure
            startedAt = $started.ToString('o')
            finishedAt = (Get-Date).ToString('o')
            exitCode = $(if ($run) { $run.exitCode } else { $null })
            costUsd = $cost
            sessionId = Get-Field $cli 'session_id'
            subtype = $subtype
            result = Get-Field $cli 'result'
            permissionDenials = Get-Field $cli 'permission_denials'
            stdout = $(if ($run -and -not $cli) { $run.stdout } else { $null })
            stderr = $(if ($run) { $run.stderr } else { $null })
        })
        Write-Host ('[{0}] {1}. Son 31 gün: {2:0.0000} $' -f $id, $(if ($ok) { 'bitti' } else { "başarısız: $failure".TrimEnd('.') }), (Get-Spent))
    }
} finally {
    try { Write-Status 'stopped' $null } catch { }
    $lock.Dispose()
}
