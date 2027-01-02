function R = aiUsageReport(opts)
%AIUSAGEREPORT AI usage record (DEL-03): which agent and tool built each component.
%   R = aiUsageReport() reads docs/ai-usage/action-log.jsonl (one line per agent
%   tool call, written by the PostToolUse hook tools/hooks/log-action.ps1) and
%   the git history, and writes docs/ai-usage/AI_USAGE.md.
%
%   A tracked file counts as built with AI when a logged action wrote or edited
%   it (Write, Edit, model tools, or a shell command that names it), or when a
%   commit that changed it carries the Claude co-author line. The roster area
%   (docs/design/agent-roster.md) comes from the file's folder; the log's own
%   role field is only filled when B2Z1_AGENT_ROLE was set in the session.
%   R.coverage is the share of components built with AI (DEL-03 asks 100 %).
arguments
    opts.Log (1,:) char = fullfile(projectRoot(), 'docs', 'ai-usage', 'action-log.jsonl')
    opts.Out (1,:) char = fullfile(projectRoot(), 'docs', 'ai-usage', 'AI_USAGE.md')
    opts.Write (1,1) logical = true
end
root = projectRoot();
A = readLog(opts.Log);
files = trackedFiles(root);
[aiCommits, allCommits] = commitFiles(root);

n = numel(files);
nAct = zeros(n, 1); first = strings(n, 1); last = strings(n, 1); viaCommit = false(n, 1);
how = strings(n, 1);
for i = 1:n
    f = files(i);
    [~, nm, ex] = fileparts(f);
    hit = A.target == f | (A.detail ~= "" & contains(A.detail, nm + ex));
    nAct(i) = nnz(hit);
    if nAct(i) > 0
        ts = sort(A.ts(hit));
        first(i) = extractBefore(ts(1), 11); last(i) = extractBefore(ts(end), 11);
        how(i) = strjoin(unique(A.tool(hit & A.target == f)), ', ');
    end
    viaCommit(i) = isKey(aiCommits, f);
end
built = nAct > 0 | viaCommit;
area = arrayfun(@areaOf, files);
R.files = table(files, area, nAct, first, last, viaCommit, built, how, ...
    'VariableNames', {'file', 'area', 'actions', 'first', 'last', 'ai_commit', 'built_with_ai', 'logged_tools'});
R.coverage = mean(built);
R.actions = numel(A.ts);
R.sessions = unique(A.session);
R.tools = sortedCounts(A.tool);
R.areas = sortedCounts(area);
R.commits = allCommits;
if opts.Write
    writeReport(opts.Out, R, A);
    fprintf('aiUsageReport: %d components, %.1f %% built with AI, %d actions -> %s\n', n, 100 * R.coverage, R.actions, opts.Out);
end
end

% -------------------------------------------------------------------------
function A = readLog(file)
txt = splitlines(string(fileread(file)));
txt = txt(strlength(txt) > 2);
n = numel(txt);
A.ts = strings(n, 1); A.session = strings(n, 1); A.tool = strings(n, 1);
A.target = strings(n, 1); A.detail = strings(n, 1); A.role = strings(n, 1); A.desc = strings(n, 1);
for k = 1:n
    try
        e = jsondecode(txt(k));
    catch
        continue                                  % a line cut by an interrupted write
    end
    A.ts(k) = str(e, 'ts'); A.session(k) = str(e, 'session'); A.tool(k) = str(e, 'tool');
    A.target(k) = str(e, 'target'); A.detail(k) = str(e, 'detail'); A.role(k) = str(e, 'role');
    A.desc(k) = str(e, 'desc');
end
keep = A.ts ~= "";
for f = string(fieldnames(A))'
    A.(f) = A.(f)(keep);
end
end

function s = str(e, f)
s = "";
if isfield(e, f) && ~isempty(e.(f)), s = string(e.(f)); end
end

function files = trackedFiles(root)
[~, out] = system(sprintf('git -C "%s" ls-files', root));
files = splitlines(string(strtrim(out)));
% components: code, models, tests, docs; not the generated record itself or third-party files
keep = ~startsWith(files, ["third_party/", "docs/ai-usage/", "results/", "slprj/"]) & ...
    endsWith(files, [".m", ".slx", ".sldd", ".md", ".urdf", ".ps1", ".json", ".csv", ".feature", ".py", ".sh", ".pt"]);
files = files(keep);
end

function [ai, n] = commitFiles(root)
% Files changed by commits that carry the Claude co-author line.
[~, out] = system(sprintf('git -C "%s" log --format=@@%%H%%n%%b --name-only', root));
blocks = split(string(out), "@@");
ai = containers.Map('KeyType', 'char', 'ValueType', 'logical');
n = 0;
for b = blocks'
    if strlength(strtrim(b)) == 0, continue, end
    n = n + 1;
    lines = splitlines(b);
    if ~any(contains(lines, "Co-Authored-By: Claude", 'IgnoreCase', true)), continue, end
    for l = lines'
        l = strtrim(l);
        if l ~= "" && ~contains(l, " ") && contains(l, "."), ai(char(l)) = true; end
    end
end
end

function a = areaOf(f)
rules = { ...
    "models/plant/", "1 Plant & environment"; "tools/plant/", "1 Plant & environment"; "robot/", "1 Plant & environment"; ...
    "models/estimation/", "1 Plant & environment (estimation)"; "tools/estimation/", "1 Plant & environment (estimation)"; ...
    "models/perception/", "2 Perception & mapping"; "tools/perception/", "2 Perception & mapping"; ...
    "models/planning/", "3 Motion planning"; "tools/planning/", "3 Motion planning"; "tools/tennis/", "3 Motion planning"; ...
    "models/control/", "4 Whole-body control"; "tools/control/", "4 Whole-body control"; ...
    "models/rl/", "5 Learning (RL)"; "tools/rl/", "5 Learning (RL)"; "models/mission/", "6 Mission (Stateflow)"; "tools/mission/", "6 Mission (Stateflow)"; ...
    "tests/", "7 Test & verification"; "tools/flights/", "7 Test & verification"; "+metrics/", "7 Test & verification"; ...
    "interfaces/", "0 Orchestrator (interfaces)"; "params/", "0 Orchestrator (interfaces)"; "models/", "0 Orchestrator (integration)"; ...
    "docs/", "9 Docs & AI usage"; "README", "9 Docs & AI usage"; "tools/plots/", "9 Docs & AI usage"; "tools/ai/", "9 Docs & AI usage"};
a = "0 Orchestrator (tooling)";
for r = 1:size(rules, 1)
    if startsWith(f, rules{r, 1}), a = rules{r, 2}; return, end
end
end

function T = sortedCounts(x)
[u, ~, j] = unique(x);
c = accumarray(j(:), 1);
[c, i] = sort(c, 'descend');
T = table(u(i), c, 'VariableNames', {'name', 'count'});
end

function writeReport(out, R, A)
F = R.files;
ts = sort(A.ts);
L = strings(0);
L(end + 1) = "# AI usage record (DEL-03)";
L(end + 1) = "";
L(end + 1) = "Generated by `tools/ai/aiUsageReport.m` from `docs/ai-usage/action-log.jsonl` and the git history. Do not edit by hand; run `aiUsageReport` again.";
L(end + 1) = "";
L(end + 1) = "## How AI was used";
L(end + 1) = "";
L(end + 1) = "Claude Code (Anthropic) wrote the code, models, tests and documents of this repository, working as the agents of `docs/design/agent-roster.md` with MATLAB R2026a and the Simulink Agentic Toolkit model tools. Mauro set the goals and requirements, reviewed every stage gate, decided on the proposals in `docs/reference/decisions.md` (several of them Mauro's own ideas, marked there), and approved every commit. A PostToolUse hook (`tools/hooks/log-action.ps1`) appends one line per agent tool call to the action log, so the record is built while the work happens, not reconstructed afterwards.";
L(end + 1) = "";
L(end + 1) = sprintf("- Logged agent actions: %d, %s to %s, in %d Claude Code session(s).", R.actions, extractBefore(ts(1), 11), extractBefore(ts(end), 11), numel(R.sessions));
L(end + 1) = sprintf("- Commits in the history: %d.", R.commits);
L(end + 1) = sprintf("- Components (tracked code, models, tests and documents): %d; built with AI: %d (**%.1f %%**).", height(F), nnz(F.built_with_ai), 100 * R.coverage);
L(end + 1) = "- Roles: the agent roles of the roster were taken by one main session working in turn, not by separate agents running at once. The area below comes from the file's folder.";
L(end + 1) = "";
L(end + 1) = "## Tools the agents used";
L(end + 1) = "";
L(end + 1) = "| Tool | Calls |";
L(end + 1) = "|---|---|";
for k = 1:min(height(R.tools), 15)
    L(end + 1) = sprintf("| %s | %d |", toolName(R.tools.name(k)), R.tools.count(k)); %#ok<AGROW>
end
L(end + 1) = "";
L(end + 1) = "## Components by roster area";
L(end + 1) = "";
L(end + 1) = "| Area | Components | Built with AI | Logged actions |";
L(end + 1) = "|---|---|---|---|";
for a = unique(F.area)'
    s = F.area == a;
    L(end + 1) = sprintf("| %s | %d | %d | %d |", a, nnz(s), nnz(F.built_with_ai(s)), sum(F.actions(s))); %#ok<AGROW>
end
L(end + 1) = "";
L(end + 1) = "## Every component";
L(end + 1) = "";
L(end + 1) = "Actions: logged tool calls that wrote, edited or named the file. AI commit: a commit with the Claude co-author line changed it.";
L(end + 1) = "";
L(end + 1) = "| File | Area | Actions | First | Last | AI commit |";
L(end + 1) = "|---|---|---|---|---|---|";
[~, i] = sortrows([F.area F.file]);
for k = i'
    L(end + 1) = sprintf("| `%s` | %s | %d | %s | %s | %s |", F.file(k), F.area(k), F.actions(k), F.first(k), F.last(k), yesNo(F.ai_commit(k))); %#ok<AGROW>
end
if any(~F.built_with_ai)
    L(end + 1) = "";
    L(end + 1) = "## Not mapped";
    L(end + 1) = "";
    for f = F.file(~F.built_with_ai)'
        L(end + 1) = "- `" + f + "`"; %#ok<AGROW>
    end
end
fid = fopen(out, 'w', 'n', 'UTF-8');
fprintf(fid, '%s\n', L);
fclose(fid);
end

function s = toolName(t)
% Plain names for the logged tool ids.
map = {"mcp__hearthbot__", "Project thread: "; "mcp__MATLAB__", "MATLAB (visible desktop): "; "mcp__matlab__", "MATLAB (Agentic Toolkit): "; ...
    "mcp__1a59c906-04da-521d-bda7-7f71b9f9e01c__", "Claude Docs: "; "mcp__Claude_Browser__", "Browser: "; "mcp__ccd_", "Claude app: "; "mcp__", ""};
s = t;
for k = 1:size(map, 1)
    if startsWith(t, map{k, 1}), s = map{k, 2} + replace(extractAfter(t, strlength(map{k, 1})), "_", " "); return, end
end
end

function s = yesNo(b)
s = "no";
if b, s = "yes"; end
end
