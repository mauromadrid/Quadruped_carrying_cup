function rbt = b2z1Tree(baseType)
%B2Z1TREE rigidBodyTree of the B2 + Z1 from robot/b2z1.urdf (controller-side model).
%   rbt = b2z1Tree('floating')  world -> base_link through a floating joint
%                               (whole-robot dynamics, total mass incl. trunk)
%   rbt = b2z1Tree('fixed')     base_link is the tree base (trunk welded),
%                               as used for joint gravity torques (NFR-02)
%   DataFormat is 'column'. Joint order of the non-fixed joints follows the
%   URDF; use b2z1JointMap to get the contract order (FR, FL, RR, RL, arm).
arguments
    baseType (1,:) char {mustBeMember(baseType, {'floating', 'fixed'})} = 'fixed'
end
urdf = fullfile(projectRoot(), 'robot', 'b2z1.urdf');
ws = warning('off', 'robotics:robotmanip:joint:ResettingHomePosition');
restore = onCleanup(@() warning(ws));
src = importrobot(urdf, 'DataFormat', 'column');
src.Gravity = [0 0 -9.81];
if strcmp(baseType, 'fixed')
    rbt = src;
    return
end

% Re-root: world -> (floating) -> base_link with the trunk inertia from the URDF.
[m, com, I] = urdfInertial(urdf, 'base_link');
rbt = rigidBodyTree('DataFormat', 'column', 'MaxNumBodies', src.NumBodies + 1);
rbt.BaseName = 'world';
rbt.Gravity = [0 0 -9.81];
base = rigidBody('base_link');
base.Joint = rigidBodyJoint('base_joint', 'floating');
base.Mass = m;
base.CenterOfMass = com;
base.Inertia = I;
addBody(rbt, base, 'world');
kids = src.Base.Children;
for k = 1:numel(kids)
    addSubtree(rbt, 'base_link', subtree(src, kids{k}.Name));
end
end

function [m, com, I] = urdfInertial(urdf, linkName)
doc = xmlread(urdf);
links = doc.getElementsByTagName('link');
for i = 0:links.getLength() - 1
    L = links.item(i);
    if ~strcmp(char(L.getAttribute('name')), linkName), continue, end
    in = L.getElementsByTagName('inertial').item(0);
    m = str2double(char(in.getElementsByTagName('mass').item(0).getAttribute('value')));
    com = str2num(char(in.getElementsByTagName('origin').item(0).getAttribute('xyz'))); %#ok<ST2NM>
    t = in.getElementsByTagName('inertia').item(0);
    g = @(a) str2double(char(t.getAttribute(a)));
    Ic = [g('ixx') g('ixy') g('ixz'); g('ixy') g('iyy') g('iyz'); g('ixz') g('iyz') g('izz')];
    % rigidBody.Inertia is about the body frame origin: parallel-axis shift.
    c = com(:);
    Io = Ic + m * (c' * c * eye(3) - c * c');
    I = [Io(1,1) Io(2,2) Io(3,3) Io(2,3) Io(1,3) Io(1,2)];
    return
end
error('Link %s not found in %s', linkName, urdf);
end
