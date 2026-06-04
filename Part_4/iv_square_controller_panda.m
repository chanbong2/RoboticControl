function [ret,do_draw] = iv_square_controller_panda(tick,q_rev,T_ee)

[ret,do_draw] = inverse_velocity_square_controller('panda',tick,q_rev,T_ee);
end
