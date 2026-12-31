# Claude job runner

Claude drops job files into the `.claude-runner\inbox` folder, this script runs them in order with `claude -p`.

## Installation

Fatih runs it once in his own PowerShell window. The runner starts at once, and then by itself in the background at every Windows logon.

```powershell
& "C:\Projects\WimbleEngine\tools\claude-runner\Install-Runner.ps1"
```

The key is stored in `%LOCALAPPDATA%\WimbleEngine\claude-runner.key` with Windows user encryption (DPAPI). Another Windows user cannot open it, programs that run as the same user can. Run the installation again to change the key, add `-Remove` at the end to uninstall.

If it cannot start in the background the reason is written to `.claude-runner\background-error.txt`.

## Starting by hand

In a PowerShell window where `ANTHROPIC_API_KEY` is defined:

```powershell
& "C:\Projects\WimbleEngine\tools\claude-runner\Start-Runner.ps1"
```

At startup the script checks with `claude auth status` that the CLI uses the API key. If it is started from inside the desktop app the CLI uses the subscription login, so the script refuses to run there.

When started by hand it runs as long as the window stays open, Ctrl+C stops it. `-TotalBudgetUsd` changes the total limit of the last 31 days (200 by default), `-MaxJobBudgetUsd` the limit of a single job (10 by default).

## Job file

`.claude-runner\inbox\<id>.json`, UTF-8. The id consists of lowercase letters, digits and hyphens and is used once. Jobs are ordered by name.

```json
{
  "prompt": "The work to do",
  "maxBudgetUsd": 1.5,
  "mode": "read",
  "model": "sonnet",
  "timeoutMinutes": 60
}
```

| Field | Description |
|---|---|
| `prompt` | Required. |
| `maxBudgetUsd` | Required. |
| `mode` | `read` (default) only reads. `edit` also changes files in the repository. Neither can run shell commands. |
| `model` | Optional. |
| `effort` | Optional: `low`, `medium`, `high`, `xhigh`, `max`. If it is left out the model's default applies, which differs by model. |
| `ultracode` | Optional, if `true` the job uses subagents and Workflow. If `effort` is left out it becomes `max`. |
| `timeoutMinutes` | Optional, 60 by default. |

A job with any other field is rejected.

### UltraCode

On 27 December 2026 Fatih allowed jobs to open subagents, max effort and UltraCode.

- Subagents stay within the limits of the job too: they cannot open a shell, cannot change files in a `read` job, and their spending is taken from `maxBudgetUsd`.
- At most 3 agents run at the same time in a Workflow. For agents opened one by one this is only an instruction, the CLI does not enforce it. Agents cannot open their own subagents.
- Worktrees are off, all agents work in the same folder. Give agents that edit at the same time separate files.
- When the budget runs out the CLI stops the running agents. The job is left unfinished, and the file changes made until then stay. Because of requests on their way the limit can be exceeded by a few dollars.
- The 26 review agents in stage 1 came to an average of 8 $ per agent at API prices (1-18 $). A single agent can fill a job's 10 $ limit. Limit the number of agents and the scope of each one in the job text.
- It takes long, keep `timeoutMinutes` high. If the time runs out the result is lost and the spending counts as the full budget.

## Result

- `.claude-runner\results\<id>.json`: `state` (`done`, `failed`, `rejected`), `result`, `costUsd`, `error`. In an UltraCode job `result` is only the last answer, the earlier ones are in `earlierResults`.
- `.claude-runner\status.json`: the state of the runner. It is renewed at least every 30 seconds; if `updatedAt` is old the runner has closed.

`costUsd` is the CLI's estimate, and the budget limit can be exceeded by a small amount. The actual spending is shown in the Console. A job whose cost cannot be read, one that crashed and an unfinished UltraCode job are taken from the total limit with at least their full budget.

The spending of 31 days is kept in `.claude-runner\spend.json`. The key is not written to the queue, the results or the repository.

## Test

Uses a fake CLI, does not connect to the API:

```powershell
& "C:\Projects\WimbleEngine\tools\claude-runner\Test-Runner.ps1"
```
