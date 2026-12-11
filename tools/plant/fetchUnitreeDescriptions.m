function dst = fetchUnitreeDescriptions()
%FETCHUNITREEDESCRIPTIONS Get the B2 and Z1 descriptions from unitree_ros (BSD-3-Clause).
%   Sparse, pinned clone into third_party/unitree_ros (gitignored, ~250 MB of
%   meshes). Credit: Unitree Robotics, https://github.com/unitreerobotics/unitree_ros
%   (DEL-06). Needs git on the system path.
COMMIT = '9f64f72886f224f1b9fb040aac9fa80c68864c99';   % pinned 2026-12-10
root = projectRoot();
dst = fullfile(root, 'third_party', 'unitree_ros');
if ~isfolder(fullfile(dst, '.git'))
    mkdir(fullfile(root, 'third_party'));
    run(sprintf(['git clone --filter=blob:none --sparse --no-checkout ' ...
        'https://github.com/unitreerobotics/unitree_ros.git "%s"'], dst));
end
run(sprintf('git -C "%s" sparse-checkout set robots/b2_description robots/z1_description', dst));
run(sprintf('git -C "%s" fetch --depth 1 origin %s', dst, COMMIT));
run(sprintf('git -C "%s" checkout -q %s', dst, COMMIT));
end

function run(cmd)
[status, out] = system(cmd);
if status ~= 0
    error('b2z1:fetch', 'Command failed: %s\n%s', cmd, out);
end
end
