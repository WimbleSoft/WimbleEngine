#Requires -Version 5.1
<#
.SYNOPSIS
  Runs the jobs dropped into the .claude-runner\inbox folder in order with `claude -p`.
.DESCRIPTION
  If Install-Runner.ps1 was used it starts in the background at logon. Starting it by hand
  needs a PowerShell window in which ANTHROPIC_API_KEY is defined.
  It only runs `claude -p`; a job file cannot give commands or extra CLI options.
  The job format is in README.md. Ctrl+C to stop.
#>
[CmdletBinding()]
param(
    # The upper limit of the total that can be spent in the last 31 days. Restarting does not reset it.
    [ValidateRange(0.01, 200)][double]$TotalBudgetUsd = 200,
    # The highest limit a single job can ask for.
    [ValidateRange(0.01, 200)][double]$MaxJobBudgetUsd = 10,
    [string]$ClaudePath,
    [string]$QueueRoot,
    # Exit when the queue is empty (for tests).
    [switch]$ExitWhenEmpty
)

Set-StrictMode -Version 2.0
$ErrorActionPreference = 'Stop'
$inv = [Globalization.CultureInfo]::InvariantCulture
$utf8 = New-Object Text.UTF8Encoding($false)

$repo = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).ProviderPath
if (-not $QueueRoot) { $QueueRoot = Join-Path $repo '.claude-runner' }

if ([string]::IsNullOrWhiteSpace($env:ANTHROPIC_API_KEY)) {
    throw 'ANTHROPIC_API_KEY is not defined in this window. Start it in the window where you defined the key.'
}
if ($env:ANTHROPIC_AUTH_TOKEN) {
    throw 'ANTHROPIC_AUTH_TOKEN is defined and takes precedence over the API key. Remove it and try again.'
}
if (-not $ClaudePath) {
    $ClaudePath = (Get-Command claude.exe -CommandType Application | Select-Object -First 1).Source
}

# Even if the key is defined the CLI can use another login (this happens inside the desktop app).
$auth = $null
try { $auth = ((& $ClaudePath auth status) -join "`n") | ConvertFrom-Json } catch { }
$method = if ($auth -and $auth.PSObject.Properties['authMethod']) { $auth.authMethod } else { 'bilinmiyor' }
if ($method -ne 'api_key') {
    throw "The Claude CLI is not using the API key (authMethod: $method). The jobs would not be charged to the credit. Start it in a separate PowerShell window."
}

$inbox = Join-Path $QueueRoot 'inbox'
$running = Join-Path $QueueRoot 'running'
$finished = Join-Path $QueueRoot 'finished'
$results = Join-Path $QueueRoot 'results'
$inbox, $running, $finished, $results | ForEach-Object { [void][IO.Directory]::CreateDirectory($_) }

function Write-JsonFile([string]$Path, $Value) {
    # The reader must not see half a file.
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

# The spending record is on disk so that the limit is not reset by a restart.
# The 31-day window keeps the limit from being exceeded in one billing period, whatever day it starts on.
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
    if ($job -isnot [Management.Automation.PSCustomObject]) { throw 'A job must be a single JSON object.' }
    $allowed = 'prompt', 'maxBudgetUsd', 'mode', 'model', 'effort', 'ultracode', 'timeoutMinutes'
    foreach ($p in $job.PSObject.Properties) {
        if ($allowed -cnotcontains $p.Name) { throw "Unknown field: $($p.Name)" }
    }
    $prompt = Get-Field $job 'prompt'
    if ($prompt -isnot [string] -or [string]::IsNullOrWhiteSpace($prompt)) { throw 'prompt cannot be empty.' }

    $rawBudget = Get-Field $job 'maxBudgetUsd'
    if ($null -eq $rawBudget -or $rawBudget -is [string] -or $rawBudget -is [bool]) { throw 'maxBudgetUsd must be a number.' }
    $budget = [double]$rawBudget
    if (-not ($budget -ge 0.01 -and $budget -le $MaxJobBudgetUsd)) { throw "maxBudgetUsd must be between 0.01 and $MaxJobBudgetUsd." }

    $mode = Get-Field $job 'mode'
    if ($null -eq $mode) { $mode = 'read' }
    if ('read', 'edit' -cnotcontains $mode) { throw 'mode must be "read" or "edit".' }

    $model = Get-Field $job 'model'
    if ($null -ne $model -and ($model -isnot [string] -or $model -cnotmatch '\A[A-Za-z0-9][A-Za-z0-9.\-]*\z')) { throw 'model is invalid.' }

    $ultracode = Get-Field $job 'ultracode'
    if ($null -eq $ultracode) { $ultracode = $false }
    if ($ultracode -isnot [bool]) { throw 'ultracode must be true or false.' }

    $effort = Get-Field $job 'effort'
    if ($null -eq $effort -and $ultracode) { $effort = 'max' }
    if ($null -ne $effort -and ($effort -isnot [string] -or 'low', 'medium', 'high', 'xhigh', 'max' -cnotcontains $effort)) {
        throw 'effort must be low, medium, high, xhigh or max.'
    }

    $timeout = Get-Field $job 'timeoutMinutes'
    if ($null -eq $timeout) { $timeout = 60 }
    $timeout = [double]$timeout
    if (-not ($timeout -gt 0 -and $timeout -le 480)) { throw 'timeoutMinutes must be between 0 and 480.' }

    return [pscustomobject]@{
        prompt = $prompt; budget = $budget; mode = $mode; model = $model
        effort = $effort; ultracode = $ultracode; timeout = $timeout
    }
}

function Get-CliArguments($Job) {
    # User settings, plugins and MCP are not loaded: both the permissions and the token use stay predictable.
    $list = @('-p', '--output-format', 'json',
        '--max-budget-usd', $Job.budget.ToString('0.####', $inv),
        '--setting-sources', 'project', '--strict-mcp-config', '--no-chrome',
        '--permission-prompts', 'none')
    $tools = 'Read,Glob,Grep'
    $denied = @()
    if ($Job.mode -eq 'edit') {
        $list += @('--permission-mode', 'acceptEdits')
        $tools += ',Edit,Write'
        # Jobs cannot change the files that define the runner, the queue or the permissions of later jobs.
        $root = '//' + $repo.Substring(0, 1).ToLowerInvariant() + $repo.Substring(2).Replace('\', '/')
        $denied += 'tools/claude-runner', '.claude-runner', '.claude' | ForEach-Object { "Edit($root/$_/**)" }
    } else {
        $list += @('--permission-mode', 'dontAsk')
    }
    if ($Job.ultracode) {
        $tools += ',Agent,Workflow'
        # Subagents are limited by --tools too. The bans are a second barrier: no agent can open a shell, or write files
        # in a read job.
        $denied += 'Bash', 'PowerShell', 'Monitor', 'Agent(isolation:*)'
        if ($Job.mode -eq 'read') { $denied += 'Edit', 'Write' }
        # Under -p Workflow wants a permission rule. The worktree ban does not apply to agents inside Workflow, there
        # the hook stops it.
        $list += @('--allowedTools', 'Workflow',
            '--settings', ('{"ultracode":true,"workflowSizeGuideline":"small",' +
                '"hooks":{"WorktreeCreate":[{"hooks":[{"type":"command","command":"exit 1"}]}]}}'),
            '--append-system-prompt', ('No agent in this job has a shell. Worktree isolation is blocked: all agents work in ' +
                'this folder, so give agents that edit in parallel separate files. Run at most 3 agents at the same time.'))
    }
    $list += @('--tools', $tools)
    if ($denied) { $list += @('--disallowedTools', ($denied -join ',')) }
    if ($Job.effort) { $list += @('--effort', $Job.effort) }
    if ($Job.model) { $list += @('--model', $Job.model) }
    return ($list | ForEach-Object { '"' + $_.Replace('"', '\"') + '"' }) -join ' '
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
    if ($Job.ultracode) {
        # By default the CLI cuts background agents off 10 minutes after Claude's last turn and discards what they did.
        $psi.EnvironmentVariables['CLAUDE_CODE_PRINT_BG_WAIT_CEILING_MS'] = ([Math]::Ceiling($Job.timeout * 60000)).ToString($inv)
        # When the budget runs out every request on its way exceeds the limit: at most 3 agents at the same time, no
        # nested agents.
        $psi.EnvironmentVariables['CLAUDE_CODE_WORKFLOW_MAX_CONCURRENT_AGENTS'] = '3'
        $psi.EnvironmentVariables['CLAUDE_CODE_MAX_SUBAGENT_SPAWN_DEPTH'] = '1'
    }

    $process = [Diagnostics.Process]::Start($psi)
    $timedOut = $false
    try {
        $out = $process.StandardOutput.ReadToEndAsync()
        $err = $process.StandardError.ReadToEndAsync()
        try {
            $bytes = $utf8.GetBytes($Job.prompt)
            $process.StandardInput.BaseStream.Write($bytes, 0, $bytes.Length)
            $process.StandardInput.Close()
        } catch [IO.IOException] { } # the CLI closed early; its error output is read below.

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
        # Ctrl+C passes through here too; no process that spends money may be left behind.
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
    # If the file name is invalid the id cannot be trusted either; it is cleaned so that the result can still be read.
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
    throw 'The runner is already open.'
}

try {
    # If the record cannot be read the limit is unknown too, so fail and stop.
    $script:ledger = @(Read-Ledger)

    # An interrupted job is not tried again: how much it spent and what it changed are unknown.
    foreach ($old in @(Get-ChildItem -LiteralPath $running -Filter '*.json' -File)) {
        Complete-Job $old.FullName $old.BaseName ([ordered]@{
            id = $old.BaseName; state = 'failed'; error = 'The runner closed before the job was done.'; costUsd = $null })
    }

    Write-Host "Ready. Waiting for jobs: $inbox"
    Write-Host ('31-day limit: {0} $. Ctrl+C to stop.' -f $TotalBudgetUsd.ToString($inv))

    while ($true) {
        # Do not take a file that is still being written.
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
            if ($id -cnotmatch '\A[a-z0-9][a-z0-9\-]{0,63}\z') { throw 'The file name can only contain lowercase letters, digits and hyphens.' }
            if (Test-Path -LiteralPath (Join-Path $results "$id.json")) { throw 'There is already a result with this id.' }
            $job = Read-Job $path
            $left = $TotalBudgetUsd - (Get-Spent)
            if ($job.budget -gt $left) { throw ('{0:0.00} $ is left in the 31-day limit, the job asks for {1:0.00} $.' -f $left, $job.budget) }
        } catch {
            Write-Host "[$id] rejected: $($_.Exception.Message)"
            Complete-Job $path $id ([ordered]@{ id = $id; state = 'rejected'; error = $_.Exception.Message; costUsd = 0 })
            continue
        }

        $active = Join-Path $running $next.Name
        Move-Item -LiteralPath $path -Destination $active
        $started = Get-Date
        # Write the full budget first: if the computer shuts down in the middle of a job the spending must not be
        # undercounted.
        $spendKey = '{0}@{1}' -f $id, $started.ToString('yyyyMMddHHmmss')
        Set-Spend $spendKey $job.budget
        Write-Status 'running' $id
        Write-Host ('[{0}] started ({1}, at most {2} $)' -f $id, $job.mode, $job.budget.ToString($inv))

        $run = $null; $failure = $null
        try { $run = Invoke-Job $job $id } catch { $failure = Hide-Key $_.Exception.Message }

        $cli = $null
        if ($run) { $cli = ConvertFrom-CliOutput $run.stdout }
        $cost = Get-Field $cli 'total_cost_usd'
        $subtype = Get-Field $cli 'subtype'
        # When the limit is reached the CLI stops the background agents. The result is partial but the CLI can still
        # report success.
        $cut = $job.ultracode -and $run -and $run.stderr -match 'Budget limit reached|Background tasks still running'
        $ok = $run -and $cli -and -not $run.timedOut -and -not $cut -and $run.exitCode -eq 0 -and
            -not (Get-Field $cli 'is_error') -and $subtype -eq 'success'
        if (-not $ok -and -not $failure) {
            if ($run.timedOut) { $failure = 'Time ran out.' }
            elseif (-not $cli) { $failure = 'The CLI output could not be read.' }
            elseif ($cut) { $failure = 'The agents were stopped before they finished the job.' }
            else { $failure = "CLI error: $subtype" }
        }

        # If the cost is unknown the record stays at the full budget. A crashed job can report 0, and the spending of
        # stopped agents can be missing.
        if ($null -ne $cost) {
            $booked = [double]$cost
            if (-not $ok -and ($job.ultracode -or $subtype -eq 'error_during_execution')) { $booked = [Math]::Max($booked, $job.budget) }
            Set-Spend $spendKey $booked
        }
        $script:lastStatus = [DateTime]::MinValue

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
            earlierResults = Get-Field $cli 'earlier_results'
            permissionDenials = Get-Field $cli 'permission_denials'
            stdout = $(if ($run -and -not $cli) { $run.stdout } else { $null })
            stderr = $(if ($run) { $run.stderr } else { $null })
        })
        Write-Host ('[{0}] {1}. Last 31 days: {2:0.0000} $' -f $id, $(if ($ok) { 'done' } else { "failed: $failure".TrimEnd('.') }), (Get-Spent))
    }
} finally {
    try { Write-Status 'stopped' $null } catch { }
    $lock.Dispose()
}
