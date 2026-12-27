function compilePlant()
%COMPILEPLANT Build the compiled (Accelerator) plant if it is out of date.
%   About 5 min after a plant change, seconds otherwise. Run it in a fresh
%   MATLAB session: once b2z1_plant has been compiled on its own (as
%   tInterfaceCompliance does) the build fails for the rest of the session
%   with "'Mass' ... is non-tunable but refers to model arguments (RT)".
%   If that happens, restart MATLAB and run compilePlant. The same error comes
%   when an old build has to be updated after a plant change: the old build is
%   then deleted (work folder) and the plant built from nothing.
try
    build();
catch err
    if ~contains(getReport(err, 'extended', 'hyperlinks', 'off'), 'non-tunable'), rethrow(err); end
    fprintf('compilePlant: the old build cannot be updated, building from nothing (about 6 min)\n');
    bdclose({'b2z1_plant_harness', 'b2z1_plant'});
    clear mex %#ok<CLMEX>  releases the old mex file
    c = Simulink.fileGenControl('get', 'CacheFolder');
    f = dir(fullfile(c, 'b2z1_plant*'));
    for k = 1:numel(f), delete(fullfile(f(k).folder, f(k).name)); end
    d = fullfile(c, 'slprj', 'sim', 'b2z1_plant');
    if isfolder(d), rmdir(d, 's'); end
    build();
end
end

function build()
load_system('b2z1_plant');
h = plantHarness(standCmd());
sim(h, 'StopTime', '0.001');
close_system(h, 0);
close_system('b2z1_plant', 0);
end
