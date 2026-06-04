function [ret,do_draw]=part1_controller_custom(tick,q_rev,T_ee)
  % tick is the simulation count, q_rev is the current joint angle vector.
  % T_ee is the transform of the end effector.
  D2R = pi/180;

  angle = 2*pi*(tick/300);
  q_target = zeros(size(q_rev));

  if length(q_rev) >= 1
    q_target(1) = 25*D2R*sin(angle);
  end

  if length(q_rev) >= 2
    q_target(2) = 40*D2R*sin(2*angle);
  end

  if length(q_rev) >= 3
    q_target(3) = 20*D2R*sin(angle + pi/2);
  end

  if length(q_rev) >= 4
    q_target(4) = 15*D2R*sin(angle);
  end

  if length(q_rev) >= 5
    q_target(5) = 10*D2R*sin(2*angle + pi/2);
  end

  if length(q_rev) >= 6
    q_target(6) = 15*D2R*sin(angle + pi/3);
  end
  
  if length(q_rev) >= 7
    q_target(7) = 10*D2R*sin(2*angle);
  end

  ret = q_target;
  do_draw = 1;
end
