function [on, q] = ballMoving(q, tracking, p, d)
%BALLMOVING Is a tracked ball in play, or does it lie still (end of the game)?
%   [on, q] = ballMoving(q, tracking, p, d): on in the steps in which the ball is more
%   than d (m) from q, its place when it last counted. A ball lying at the net stays in
%   view and is tracked for good; its place is steady, but its speed estimate reaches
%   11 m/s when the filter restarts (mission seed 3, 2026-12-29), so the place decides.
%#codegen
on = tracking && norm(p(:) - q) > d;
if on, q = p(:); end
end
