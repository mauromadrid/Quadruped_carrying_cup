function k = scenarioKey(scn)
%SCENARIOKEY The ScenarioBus fields used by the plant, as one vector.
%#codegen
k = [double(scn.env); scn.mu; scn.payload_scale; scn.riser_dh(:); scn.tread_dd(:); scn.start_pose(:); ...
    double(scn.launch_count); scn.launch_t(:); scn.launch_speed(:); scn.launch_aim(:); scn.launch_side(:); scn.launch_spin(:)];
end