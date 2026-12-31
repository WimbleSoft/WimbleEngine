<#
.SYNOPSIS
  Installs the runner so that it starts in the background when Windows is logged on. Fatih runs it once.
.DESCRIPTION
  The key is stored with Windows' user encryption (DPAPI). Run it again to change the key.
  To remove it, -Remove: deletes the task and the stored key.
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
        throw 'A job is running right now. Try again when it is done.'
    }
    Stop-ScheduledTask -TaskName $taskName
    Start-Sleep -Seconds 2
}

if ($Remove) {
    if ($existing) { Unregister-ScheduledTask -TaskName $taskName -Confirm:$false }
    if (Test-Path -LiteralPath $keyFile) { Remove-Item -LiteralPath $keyFile -Force -Confirm:$false }
    Write-Host 'Removed.'
    return
}

if ([string]::IsNullOrWhiteSpace($env:ANTHROPIC_API_KEY)) {
    $secure = Read-Host 'API key' -AsSecureString
} else {
    Write-Host 'Using the key defined in this window.'
    $secure = ConvertTo-SecureString $env:ANTHROPIC_API_KEY.Trim() -AsPlainText -Force
}
if ($secure.Length -eq 0) { throw 'The key is empty.' }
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
    -Description 'WimbleEngine: runs the jobs in the .claude-runner\inbox folder with claude -p.'

$since = Get-Date
try {
    Register-ScheduledTask -TaskName $taskName -InputObject $task -Force | Out-Null
} catch [Microsoft.Management.Infrastructure.CimException] {
    throw "The task could not be registered: $($_.Exception.Message) Open PowerShell as administrator and try again."
}
Start-ScheduledTask -TaskName $taskName
Write-Host 'Starting...'
while ((Get-Date) -lt $since.AddSeconds(45)) {
    Start-Sleep -Seconds 1
    if ((Test-Path -LiteralPath $errorFile) -and (Get-Item -LiteralPath $errorFile).LastWriteTime -ge $since) {
        throw "It could not start: $([IO.File]::ReadAllText($errorFile))"
    }
    if ((Test-Path -LiteralPath $statusFile) -and (Get-Item -LiteralPath $statusFile).LastWriteTime -ge $since) {
        Write-Host 'Installed and running. You can close this window. It will start by itself when you log on.'
        return
    }
}
throw 'The task did not respond within 45 seconds.'
