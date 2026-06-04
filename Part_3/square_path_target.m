function [p_goal,side_idx,s] = square_path_target(tick,center,side_len,ticks_per_side)

if nargin < 4
    ticks_per_side = 100;
end

half_side = side_len/2;
vertices = [ ...
    center(:) + [-half_side;-half_side;0], ...
    center(:) + [ half_side;-half_side;0], ...
    center(:) + [ half_side; half_side;0], ...
    center(:) + [-half_side; half_side;0] ...
    ];

local_tick = mod(tick-1,4*ticks_per_side);
side_idx = floor(local_tick/ticks_per_side) + 1;
s = mod(local_tick,ticks_per_side) / ticks_per_side;

p0 = vertices(:,side_idx);
p1 = vertices(:,mod(side_idx,4)+1);
p_goal = (1-s)*p0 + s*p1;
end
