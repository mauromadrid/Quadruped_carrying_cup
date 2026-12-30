function buildCupArm()
%BUILDCUPARM Compile the cup path, arm controller and water model for MuJoCo.
%   Writes tools/rl/cup/cuparm.dll (MATLAB Coder, C compiler) from cup/cupArmBatch.m,
%   used by cupsim.py. Run it again after a change of rlCup, cupPlan, armTask,
%   armCarry, plantSlosh or their parameters. cup/params.txt holds the cup's data.
d = fullfile(fileparts(mfilename('fullpath')), 'cup');
addpath(d); clean = onCleanup(@() rmpath(d));
C = controlWParams(); R = rlLegsParams(); PP = plantParams();
P.rl = struct('dt', R.dt, 'w_ref', R.w_ref, 'cup', R.cup);
P.ctl = struct('arm', C.arm, 'dt', C.dt);
P.plant = struct('g', PP.g, 'cup', struct('held', true, 'wn', PP.cup.wn, 'zeta', PP.cup.zeta, 'R', PP.cup.R), 'motor', PP.motor);
P.ee = stubData('EeRefBus'); P.ee.task = EeTask.CARRY_CUP;
P.est = stubData('RobotStateBus'); P.cmd = stubData('ActuatorCmdBus');
P.fh = stubData('FootholdPlanBus'); P.cup0 = stubData('CupStateBus');
f = fopen(fullfile(d, 'params.txt'), 'w');
fprintf(f, 'freeboard=%.6g\nmass=%.6g\ncom=%s\nmoi=%s\ntcp=%s\nq_home=%s\n', PP.cup.freeboard, PP.cup.mass, num2str(PP.cup.com', '%.6g '), ...
    num2str(PP.cup.moi, '%.6g '), num2str(PP.tcp_offset', '%.6g '), num2str(R.cup.q_home(:)', '%.6g '));
fclose(f);
N = 48;                                      % robots, as in cupsim.py
c = coder.config('dll'); c.TargetLang = 'C'; c.GenerateReport = false; c.EnableOpenMP = false;
out = fullfile(projectRoot(), 'work', 'cuparm');
if ~isfolder(out), mkdir(out); end
codegen('-config', c, 'cupArmBatch', '-args', {0, 0, 0, 0, zeros(68, N), zeros(52, N), coder.Constant(P)}, '-d', out, '-o', fullfile(out, 'cuparm'));
copyfile(fullfile(out, 'cuparm.dll'), fullfile(d, 'cuparm.dll'));
end
