function ensurePlant()
%ENSUREPLANT Build the compiled plant once per session, before the first flight.
%   The build only works on its own (compilePlant), not when a flight of the
%   whole model starts it ("non-tunable but refers to model arguments (RT)"):
%   in a fresh clone the first flight failed. About 6 min the first time and
%   after a plant change, else seconds. Skipped when b2z1_plant is open
%   (compilePlant closes it without saving).
persistent done
if ~isempty(done) || bdIsLoaded('b2z1_plant'), return, end
compilePlant();
done = true;
end
