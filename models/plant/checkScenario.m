function ok = checkScenario(scn, RT)
%CHECKSCENARIO True if ScenarioBus and the plant's RT agree. The Assertion
%   block scenario_matches_RT stops the run otherwise: build both from
%   makeScenario (makeSimInput does).
%#codegen
ok = all(abs(scenarioKey(scn) - RT.scn_key) < 1e-9);
end