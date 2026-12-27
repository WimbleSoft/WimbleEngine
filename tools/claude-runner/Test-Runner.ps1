#Requires -Version 5.1
# Start-Runner.ps1'i sahte bir CLI ile dener. API'ye bağlanmaz, gerçek anahtar kullanmaz.
Set-StrictMode -Version 2.0
$ErrorActionPreference = 'Stop'

$root = Join-Path ([IO.Path]::GetTempPath()) ('claude-runner-test-' + [guid]::NewGuid().ToString('N'))
$queue = Join-Path $root 'queue'
$inbox = Join-Path $queue 'inbox'
[void][IO.Directory]::CreateDirectory($inbox)
[void][IO.Directory]::CreateDirectory((Join-Path $queue 'running'))
$fake = Join-Path $root 'fake-claude.exe'
$utf8 = New-Object Text.UTF8Encoding($false)

$source = @'
using System; using System.IO; using System.Text; using System.Threading;
class P {
  static string Q(string s) { return "\"" + s.Replace("\\","\\\\").Replace("\"","\\\"").Replace("\r","").Replace("\n","\\n") + "\""; }
  static int Main(string[] a) {
    if (a.Length > 0 && a[0] == "auth") { Console.Write("{\"authMethod\":\"" + (Environment.GetEnvironmentVariable("FAKE_AUTH") ?? "api_key") + "\"}"); return 0; }
    var input = new StreamReader(Console.OpenStandardInput(), new UTF8Encoding(false)).ReadToEnd();
    var o = new StreamWriter(Console.OpenStandardOutput(), new UTF8Encoding(false)); o.AutoFlush = true;
    if (input.StartsWith("SLEEP")) Thread.Sleep(60000);
    if (input.StartsWith("GARBAGE")) { o.Write("not json " + Environment.GetEnvironmentVariable("ANTHROPIC_API_KEY")); return 1; }
    bool crash = input.StartsWith("CRASH"), bad = crash || input.StartsWith("ISERROR");
    if (input.StartsWith("CUT")) Console.Error.Write("Budget limit reached");
    string env = " |wait=" + Environment.GetEnvironmentVariable("CLAUDE_CODE_PRINT_BG_WAIT_CEILING_MS") + "|agents=" +
      Environment.GetEnvironmentVariable("CLAUDE_CODE_WORKFLOW_MAX_CONCURRENT_AGENTS") + "|depth=" + Environment.GetEnvironmentVariable("CLAUDE_CODE_MAX_SUBAGENT_SPAWN_DEPTH");
    o.Write("{\"type\":\"result\",\"subtype\":\"" + (crash ? "error_during_execution" : "success") + "\",\"is_error\":" + (bad ? "true" : "false") +
      ",\"total_cost_usd\":" + (crash ? "0" : "0.25") + ",\"session_id\":\"s1\",\"earlier_results\":[\"first answer\"],\"result\":" + Q(input + "|" + string.Join(" ", a) + env) + "}");
    return 0;
  }
}
'@
# csc doğrudan çağrılır: Add-Type ile exe üretmek PowerShell 7'de desteklenmiyor.
$cs = Join-Path $root 'fake.cs'
[IO.File]::WriteAllText($cs, $source, $utf8)
& "$env:SystemRoot\Microsoft.NET\Framework64\v4.0.30319\csc.exe" /nologo "/out:$fake" $cs
if ($LASTEXITCODE -ne 0) { throw 'Sahte CLI derlenemedi.' }

function Add-Job([string]$Id, [string]$Json) { [IO.File]::WriteAllText((Join-Path $inbox "$Id.json"), $Json, $utf8) }
function Get-Result([string]$Id) { [IO.File]::ReadAllText((Join-Path $queue "results\$Id.json"), $utf8) | ConvertFrom-Json }
$script:failed = 0
function Assert([string]$Name, [bool]$Condition) {
    if ($Condition) { Write-Host "  ok   $Name" } else { Write-Host "  HATA $Name"; $script:failed++ }
}

$runner = Join-Path $PSScriptRoot 'Start-Runner.ps1'
$secret = 'fake-key-for-test-1234567890'
$oldKey = $env:ANTHROPIC_API_KEY
$oldToken = $env:ANTHROPIC_AUTH_TOKEN
try {
    $env:ANTHROPIC_AUTH_TOKEN = $null
    $env:ANTHROPIC_API_KEY = $null
    $message = ''
    try { & $runner -QueueRoot $queue -ClaudePath $fake -ExitWhenEmpty } catch { $message = $_.Exception.Message }
    Assert 'anahtar yoksa başlamaz' ($message -like '*ANTHROPIC_API_KEY*')

    $env:ANTHROPIC_API_KEY = $secret
    $env:FAKE_AUTH = 'claude.ai'
    $message = ''
    try { & $runner -QueueRoot $queue -ClaudePath $fake -ExitWhenEmpty } catch { $message = $_.Exception.Message }
    Assert 'CLI anahtarı kullanmıyorsa başlamaz' ($message -like '*authMethod: claude.ai*')
    $env:FAKE_AUTH = $null

    [IO.File]::WriteAllText((Join-Path $queue 'running\orphan.json'), '{}', $utf8)
    Add-Job 'a-read' '{"prompt":"Türkçe ğüşıöç \"tırnak\"\nikinci satır","maxBudgetUsd":0.5}'
    Add-Job 'b-edit' '{"prompt":"düzenle","maxBudgetUsd":1.5,"mode":"edit","model":"sonnet"}'
    Add-Job 'c-garbage' '{"prompt":"GARBAGE","maxBudgetUsd":1}'
    Add-Job 'd-error' '{"prompt":"ISERROR","maxBudgetUsd":1}'
    Add-Job 'e-timeout' '{"prompt":"SLEEP","maxBudgetUsd":1,"timeoutMinutes":0.05}'
    Add-Job 'f-field' '{"prompt":"x","maxBudgetUsd":1,"command":"calc"}'
    Add-Job 'g-nobudget' '{"prompt":"x"}'
    Add-Job 'h-mode' '{"prompt":"x","maxBudgetUsd":1,"mode":"bypassPermissions"}'
    Add-Job 'i-model' '{"prompt":"x","maxBudgetUsd":1,"model":"a\" --dangerously-skip-permissions"}'
    Add-Job 'j-badjson' '{"prompt":'
    Add-Job 'k-negative' '{"prompt":"x","maxBudgetUsd":-1}'
    Add-Job 'l-overtotal' '{"prompt":"x","maxBudgetUsd":3}'
    Add-Job 'm b_ad' '{"prompt":"x","maxBudgetUsd":1}'
    & $runner -QueueRoot $queue -ClaudePath $fake -ExitWhenEmpty -TotalBudgetUsd 5

    $a = Get-Result 'a-read'
    Assert 'iş biter' ($a.state -eq 'done' -and $a.costUsd -eq 0.25)
    Assert 'Türkçe karakter ve tırnak korunur' ($a.result.StartsWith("Türkçe ğüşıöç `"tırnak`"`nikinci satır|"))
    Assert 'bütçe CLI''a geçer' ($a.result -like '*--max-budget-usd 0.5 *')
    Assert 'read düzenleme aracı almaz' ($a.result -like '*--tools Read,Glob,Grep*' -and $a.result -notlike '*Write*')
    $b = Get-Result 'b-edit'
    Assert 'edit kabuk aracı almaz' ($b.result -like '*--tools Read,Glob,Grep,Edit,Write *' -and $b.result -notlike '*Bash*' -and $b.result -notlike '*PowerShell*')
    Assert 'edit çalıştırıcıyı ve izin dosyalarını değiştiremez' ($b.result -like
        '*--disallowedTools Edit(//*/tools/claude-runner/`*`*),Edit(//*/.claude-runner/`*`*),Edit(//*/.claude/`*`*) *')
    Assert 'edit yalnızca düzenlemeyi kendiliğinden onaylar' ($b.result -like
        '*--setting-sources project --strict-mcp-config *--permission-prompts none --permission-mode acceptEdits *')
    Assert 'model geçer' ($b.result -like '*--model sonnet*')
    $agents = 'Agent|Workflow|--effort|ultracode|(wait|agents|depth)=\d'
    Assert 'alt ajan istenmeden açılmaz' (($a.result + $b.result) -cnotmatch $agents)
    Assert 'bozuk çıktı başarısız sayılır' ((Get-Result 'c-garbage').state -eq 'failed')
    Assert 'is_error başarısız sayılır' ((Get-Result 'd-error').state -eq 'failed')
    Assert 'süre sınırı işler' ((Get-Result 'e-timeout').error -eq 'Süre doldu.')
    foreach ($id in 'f-field', 'g-nobudget', 'h-mode', 'i-model', 'j-badjson', 'k-negative', 'm_b_ad') {
        Assert "reddedilir: $id" ((Get-Result $id).state -eq 'rejected')
    }
    # 0.25 * 3 + maliyeti bilinmeyen iki işin tam bütçesi = 2.75; kalan 2.25 < 3
    Assert 'toplam sınır işler' ((Get-Result 'l-overtotal').state -eq 'rejected')
    Assert 'yarım kalan iş yeniden çalışmaz' ((Get-Result 'orphan').state -eq 'failed')
    $status = [IO.File]::ReadAllText((Join-Path $queue 'status.json'), $utf8) | ConvertFrom-Json
    Assert 'harcama toplanır' ($status.state -eq 'stopped' -and $status.spentUsd -eq 2.75)

    Add-Job 'n-restart' '{"prompt":"x","maxBudgetUsd":3}'
    & $runner -QueueRoot $queue -ClaudePath $fake -ExitWhenEmpty -TotalBudgetUsd 5
    Assert 'yeniden başlatmak sınırı sıfırlamaz' ((Get-Result 'n-restart').state -eq 'rejected')

    $ledger = Join-Path $queue 'spend.json'
    $old = [IO.File]::ReadAllText($ledger, $utf8) | ConvertFrom-Json
    foreach ($e in $old.entries) { $e.at -= 32 * 86400 }
    [IO.File]::WriteAllText($ledger, ($old | ConvertTo-Json -Depth 5), $utf8)
    Add-Job 'o-expired' '{"prompt":"x","maxBudgetUsd":3}'
    & $runner -QueueRoot $queue -ClaudePath $fake -ExitWhenEmpty -TotalBudgetUsd 5
    Assert '31 günden eski harcama düşer' ((Get-Result 'o-expired').state -eq 'done')

    Add-Job 'q-effort' '{"prompt":"x","maxBudgetUsd":1,"effort":"high"}'
    Add-Job 'r-ultra-read' '{"prompt":"x","maxBudgetUsd":1,"ultracode":true}'
    Add-Job 's-ultra-edit' '{"prompt":"x","maxBudgetUsd":1,"mode":"edit","ultracode":true,"effort":"xhigh","model":"sonnet"}'
    Add-Job 't-ultra-off' '{"prompt":"x","maxBudgetUsd":1,"ultracode":false}'
    Add-Job 'u-badeffort' '{"prompt":"x","maxBudgetUsd":1,"effort":"ultracode"}'
    Add-Job 'v-arrayeffort' '{"prompt":"x","maxBudgetUsd":1,"effort":["max","low"]}'
    Add-Job 'v-caseeffort' '{"prompt":"x","maxBudgetUsd":1,"effort":"Max"}'
    Add-Job 'v-numbermodel' '{"prompt":"x","maxBudgetUsd":1,"model":5}'
    Add-Job 'w-badultra' '{"prompt":"x","maxBudgetUsd":1,"ultracode":"true"}'
    Add-Job 'x-ultrabudget' '{"prompt":"x","maxBudgetUsd":10.5,"ultracode":true}'
    Add-Job 'y-ultra-cut' '{"prompt":"CUT","maxBudgetUsd":2,"ultracode":true,"timeoutMinutes":1.5}'
    Add-Job 'z-crash' '{"prompt":"CRASH","maxBudgetUsd":3}'
    & $runner -QueueRoot $queue -ClaudePath $fake -ExitWhenEmpty
    $q = (Get-Result 'q-effort').result
    Assert 'effort tek başına alt ajan açmaz' ($q -like '*--effort high*' -and $q.Replace('--effort', '') -cnotmatch $agents)
    Assert 'önceki yanıtlar kaybolmaz' (@((Get-Result 'q-effort').earlierResults) -contains 'first answer')
    $r = (Get-Result 'r-ultra-read').result
    Assert 'ultracode max eforla ve alt ajanla çalışır' ($r -like '*--tools Read,Glob,Grep,Agent,Workflow *' -and
        $r -like '*--effort max*' -and $r -like '*--allowedTools Workflow --settings {"ultracode":true,"workflowSizeGuideline":"small",*')
    Assert 'ultracode read işinde dosya yazamaz' ($r -like '*--permission-mode dontAsk *' -and
        $r -like '*--disallowedTools Bash,PowerShell,Monitor,Agent(isolation:`*),Edit,Write *')
    Assert 'worktree açılamaz' ($r -like '*"hooks":{"WorktreeCreate":`[{"hooks":`[{"type":"command","command":"exit 1"}`]}`]}} *' -and
        $r -like '*--append-system-prompt No agent in this job has a shell. Worktree isolation is blocked*')
    Assert 'arkadaki ajanlar 10 dakikada kesilmez, sayıları sınırlı' ($r -like '*Run at most 3 agents at the same time.*' -and
        $r.EndsWith('|wait=3600000|agents=3|depth=1'))
    $s = (Get-Result 's-ultra-edit').result
    Assert 'ultracode edit işinde kabuk yasak' ($s -like '*--tools Read,Glob,Grep,Edit,Write,Agent,Workflow *' -and
        $s -like '*--permission-mode acceptEdits *' -and $s -like '*--disallowedTools Edit(//*/.claude/`*`*),Bash,PowerShell,Monitor,Agent(isolation:`*) *')
    Assert 'effort ve model ultracode ile birlikte geçer' ($s -like '*--effort xhigh --model sonnet*')
    Assert 'ultracode false alt ajan açmaz' ((Get-Result 't-ultra-off').result -cnotmatch $agents)
    foreach ($id in 'u-badeffort', 'v-arrayeffort', 'v-caseeffort', 'v-numbermodel', 'w-badultra', 'x-ultrabudget') {
        Assert "reddedilir: $id" ((Get-Result $id).state -eq 'rejected')
    }
    $booked = @{}
    ([IO.File]::ReadAllText($ledger, $utf8) | ConvertFrom-Json).entries | ForEach-Object { $booked[($_.key -split '@')[0]] = $_.usd }
    $cut = Get-Result 'y-ultra-cut'
    Assert 'ajanları durdurulan iş bitmiş sayılmaz' ($cut.state -eq 'failed' -and $cut.result.EndsWith('|wait=90000|agents=3|depth=1'))
    Assert 'yarım kalan ultracode işi tam bütçesiyle yazılır' ($booked['y-ultra-cut'] -eq 2 -and $booked['r-ultra-read'] -eq 0.25)
    Assert 'çöken iş sıfır yazılmaz' ((Get-Result 'z-crash').state -eq 'failed' -and $booked['z-crash'] -eq 3)

    [IO.File]::WriteAllText($ledger, 'bozuk', $utf8)
    Add-Job 'p-corrupt' '{"prompt":"x","maxBudgetUsd":1}'
    $stopped = $false
    try { & $runner -QueueRoot $queue -ClaudePath $fake -ExitWhenEmpty } catch { $stopped = $true }
    Assert 'harcama kaydı bozuksa iş çalışmaz' ($stopped -and (Test-Path (Join-Path $inbox 'p-corrupt.json')))

    $leak = @(Get-ChildItem -LiteralPath $queue -Recurse -File | Where-Object { [IO.File]::ReadAllText($_.FullName).Contains($secret) })
    Assert 'anahtar hiçbir dosyada yok' ($leak.Count -eq 0)
} finally {
    $env:ANTHROPIC_API_KEY = $oldKey
    $env:ANTHROPIC_AUTH_TOKEN = $oldToken
    $env:FAKE_AUTH = $null
    Remove-Item -LiteralPath $root -Recurse -Force -Confirm:$false
}
if ($script:failed) { throw "$($script:failed) test başarısız." }
Write-Host 'Bütün testler geçti.'
