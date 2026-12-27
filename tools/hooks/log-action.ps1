# Action-log hook for the AI usage record (DEL-03).
# Claude Code runs this after every tool call (PostToolUse) and passes the
# hook event as JSON on stdin. One JSON line per action is appended to
# docs/ai-usage/action-log.jsonl. The hook never blocks the agent: any error
# is swallowed and the script exits 0.
$ErrorActionPreference = 'Stop'
try {
    $raw = [Console]::In.ReadToEnd()
    if (-not $raw) { exit 0 }
    $ev = $raw | ConvertFrom-Json

    $root = $env:CLAUDE_PROJECT_DIR
    if (-not $root) { $root = Split-Path -Parent (Split-Path -Parent $PSScriptRoot) }
    $logDir = Join-Path $root 'docs\ai-usage'
    if (-not (Test-Path $logDir)) { New-Item -ItemType Directory -Force $logDir | Out-Null }
    $logFile = Join-Path $logDir 'action-log.jsonl'

    function Get-Short([string]$s, [int]$n) {
        if (-not $s) { return $null }
        $s = $s -replace '\s+', ' '
        if ($s.Length -gt $n) { return $s.Substring(0, $n) + '...' }
        return $s
    }
    function Get-Rel([string]$p) {
        if (-not $p) { return $null }
        $full = $p -replace '/', '\'
        $r = $root -replace '/', '\'
        if ($full.StartsWith($r, [StringComparison]::OrdinalIgnoreCase)) {
            return ($full.Substring($r.Length).TrimStart('\') -replace '\\', '/')
        }
        return ($full -replace '\\', '/')
    }

    $in = $ev.tool_input
    $target = $null
    $detail = $null
    if ($in) {
        foreach ($k in 'file_path', 'notebook_path', 'script_path', 'model', 'gherkin_file', 'path') {
            if ($in.PSObject.Properties[$k] -and $in.$k) { $target = Get-Rel ([string]$in.$k); break }
        }
        if ($in.PSObject.Properties['command']) { $detail = Get-Short ([string]$in.command) 300 }
        elseif ($in.PSObject.Properties['code']) { $detail = Get-Short ([string]$in.code) 300 }
        elseif ($in.PSObject.Properties['operations']) { $detail = Get-Short ([string]$in.operations) 300 }
        elseif ($in.PSObject.Properties['pattern']) { $detail = Get-Short ([string]$in.pattern) 120 }
        if ($in.PSObject.Properties['description'] -and $in.description) {
            $desc = Get-Short ([string]$in.description) 200
        }
    }

    $rec = [ordered]@{
        ts         = (Get-Date).ToUniversalTime().ToString('yyyy-MM-ddTHH:mm:ssZ')
        session    = $ev.session_id
        agent_id   = $ev.agent_id
        agent_type = $ev.agent_type
        role       = $env:B2Z1_AGENT_ROLE
        tool       = $ev.tool_name
        target     = $target
        desc       = $desc
        detail     = $detail
    }
    $line = ($rec | ConvertTo-Json -Compress -Depth 3) + "`n"
    [IO.File]::AppendAllText($logFile, $line, (New-Object Text.UTF8Encoding($false)))
} catch {
    # Never fail the agent's tool call because of logging.
}
exit 0
