<#
.SYNOPSIS
  Çalıştırıcıyı, Windows oturumu açılınca arka planda başlayacak şekilde kurar. Fatih bir kez çalıştırır.
.DESCRIPTION
  Anahtar Windows'un kullanıcı şifrelemesiyle (DPAPI) saklanır. Anahtarı değiştirmek için yeniden çalıştır.
  Kaldırmak için -Remove: görevi ve kayıtlı anahtarı siler.
#>
[CmdletBinding()]
param([switch]$Remove)

Set-StrictMode -Version 2.0
$ErrorActionPreference = 'Stop'
$taskName = 'WimbleEngine Claude Runner'
$keyFile = Join-Path $env:LOCALAPPDATA 'WimbleEngine\claude-runner.key'
$queue = Join-Path (Resolve-Path (Join-Path $PSScriptRoot '..\..')).ProviderPath '.claude-runner'
$statusFile = Join-Path $queue 'status.json'
$errorFile = Join-Path $queue 'background-error.txt'

$existing = Get-ScheduledTask -TaskName $taskName -ErrorAction SilentlyContinue
if ($existing -and $existing.State -eq 'Running') {
    if ((Test-Path -LiteralPath $statusFile) -and ([IO.File]::ReadAllText($statusFile) | ConvertFrom-Json).state -eq 'running') {
        throw 'Şu an bir iş çalışıyor. Bitince yeniden dene.'
    }
    Stop-ScheduledTask -TaskName $taskName
    Start-Sleep -Seconds 2
}

if ($Remove) {
    if ($existing) { Unregister-ScheduledTask -TaskName $taskName -Confirm:$false }
    if (Test-Path -LiteralPath $keyFile) { Remove-Item -LiteralPath $keyFile -Force -Confirm:$false }
    Write-Host 'Kaldırıldı.'
    return
}

if ([string]::IsNullOrWhiteSpace($env:ANTHROPIC_API_KEY)) {
    $secure = Read-Host 'API anahtarı' -AsSecureString
} else {
    Write-Host 'Bu pencerede tanımlı olan anahtar kullanılıyor.'
    $secure = ConvertTo-SecureString $env:ANTHROPIC_API_KEY.Trim() -AsPlainText -Force
}
if ($secure.Length -eq 0) { throw 'Anahtar boş.' }
[void][IO.Directory]::CreateDirectory((Split-Path $keyFile))
[IO.File]::WriteAllText($keyFile, (ConvertFrom-SecureString $secure))

$user = [Security.Principal.WindowsIdentity]::GetCurrent().Name
$script = Join-Path $PSScriptRoot 'Start-Background.ps1'
$action = New-ScheduledTaskAction -Execute "$env:SystemRoot\System32\WindowsPowerShell\v1.0\powershell.exe" `
    -Argument "-NoProfile -NonInteractive -WindowStyle Hidden -ExecutionPolicy RemoteSigned -File `"$script`""
$settings = New-ScheduledTaskSettingsSet -MultipleInstances IgnoreNew -ExecutionTimeLimit ([TimeSpan]::Zero) `
    -AllowStartIfOnBatteries -DontStopIfGoingOnBatteries -StartWhenAvailable
$principal = New-ScheduledTaskPrincipal -UserId $user -LogonType Interactive -RunLevel Limited
$task = New-ScheduledTask -Action $action -Settings $settings -Principal $principal `
    -Trigger (New-ScheduledTaskTrigger -AtLogOn -User $user) `
    -Description 'WimbleEngine: .claude-runner\inbox klasöründeki işleri claude -p ile çalıştırır.'

$since = Get-Date
try {
    Register-ScheduledTask -TaskName $taskName -InputObject $task -Force | Out-Null
} catch [Microsoft.Management.Infrastructure.CimException] {
    throw "Görev kaydedilemedi: $($_.Exception.Message) PowerShell'i yönetici olarak açıp yeniden dene."
}
Start-ScheduledTask -TaskName $taskName
Write-Host 'Başlatılıyor...'
while ((Get-Date) -lt $since.AddSeconds(45)) {
    Start-Sleep -Seconds 1
    if ((Test-Path -LiteralPath $errorFile) -and (Get-Item -LiteralPath $errorFile).LastWriteTime -ge $since) {
        throw "Başlayamadı: $([IO.File]::ReadAllText($errorFile))"
    }
    if ((Test-Path -LiteralPath $statusFile) -and (Get-Item -LiteralPath $statusFile).LastWriteTime -ge $since) {
        Write-Host 'Kuruldu ve çalışıyor. Bu pencereyi kapatabilirsin. Oturum açtığında kendiliğinden başlayacak.'
        return
    }
}
throw 'Görev 45 saniyede yanıt vermedi.'
