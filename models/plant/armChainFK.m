function pts = armChainFK(q18, pB, RB)
%ARMCHAINFK Z1 joint origins from the mount to the gripper (W, 3 x K), from b2z1Tree. Offline use.
persistent rb idx
if isempty(rb)
    rb = b2z1Tree('fixed');
    [~, idx] = b2z1JointMap(rb);
end
qc = homeConfiguration(rb);
qc(idx) = q18;
names = {'link00', 'link01', 'link02', 'link03', 'link04', 'link05', 'link06', 'gripperStator'};
pts = zeros(3, numel(names));
for j = 1:numel(names)
    T = getTransform(rb, qc, names{j});
    pts(:, j) = RB * T(1:3, 4) + pB(:);
end
p = defaultParams();
tcp = getTransform(rb, qc, 'gripperStator') * [p.robot.tcp_offset(:); 1];
pts = [pts, RB * tcp(1:3) + pB(:)];
end