function compilePlant()
%COMPILEPLANT Build the compiled (Accelerator) plant if it is out of date.
%   About 5 min after a plant change, seconds otherwise. Run it in a fresh
%   MATLAB session: once b2z1_plant has been compiled on its own (as
%   tInterfaceCompliance does) the build fails for the rest of the session
%   with "'Mass' ... is non-tunable but refers to model arguments (RT)".
%   If that happens, restart MATLAB and run compilePlant.
load_system('b2z1_plant');
h = plantHarness(standCmd());
sim(h, 'StopTime', '0.001');
close_system(h, 0);
close_system('b2z1_plant', 0);
end