function k = scenarioKey(scn)
%SCENARIOKEY The ScenarioBus fields used by the plant, as one vector.
%#codegen
k = [double(scn.env); scn.mu; scn.payload_scale; scn.riser_dh(:); scn.tread_dd(:); scn.start_pose(:)];
end