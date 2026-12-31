# The scheduled task runs this: it loads the encrypted key only into the environment of this process, then starts the
# runner.
$ErrorActionPreference = 'Stop'
$queue = Join-Path (Resolve-Path (Join-Path $PSScriptRoot '..\..')).ProviderPath '.claude-runner'
$errorFile = Join-Path $queue 'background-error.txt'
[void][IO.Directory]::CreateDirectory($queue)
try {
    if (Test-Path -LiteralPath $errorFile) { Remove-Item -LiteralPath $errorFile -Force -Confirm:$false }
    $keyFile = Join-Path $env:LOCALAPPDATA 'WimbleEngine\claude-runner.key'
    $secure = [IO.File]::ReadAllText($keyFile).Trim() | ConvertTo-SecureString
    $env:ANTHROPIC_API_KEY = (New-Object Net.NetworkCredential('', $secure)).Password
    & (Join-Path $PSScriptRoot 'Start-Runner.ps1')
} catch {
    [IO.File]::WriteAllText($errorFile, "$(Get-Date -Format o) $($_.Exception.Message)", (New-Object Text.UTF8Encoding($false)))
    exit 1
}
