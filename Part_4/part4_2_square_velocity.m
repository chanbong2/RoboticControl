function [summary,data] = part4_2_square_velocity()

[summary,data] = analyze_square_velocity_jacobian('do_plot',true);
visualize_square_velocity_jacobian(data,'pause_sec',0.015);
end
