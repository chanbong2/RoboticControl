function rows = mdh_params_kinova()

rows = [];

rows = [rows; tz( 0.1564); rx(-pi);    rz_joint(1)];
rows = [rows; tz(-0.1284); rx( pi/2);  rz_joint(2)];
rows = [rows; ty(-0.4100); rx( pi);    rz_joint(3)];
rows = [rows; ty( 0.2084); rx( pi/2);  rz_joint(4)];
rows = [rows; tz(-0.1059); rx(-pi/2);  rz_joint(5)];
rows = [rows; ty( 0.1059); rx( pi/2);  rz_joint(6)];
rows = [rows; tz(-0.0615); rz(-pi);    rx( pi)];
end

function row = rx(alpha)
row = [0, alpha, 0, 0, 0];
end

function row = rz(theta)
row = [0, 0, 0, theta, 0];
end

function row = rz_joint(q_idx)
row = [0, 0, 0, 0, q_idx];
end

function row = tx(a)
row = [a, 0, 0, 0, 0];
end

function row = tz(d)
row = [0, 0, d, 0, 0];
end

function rows = ty(y)
rows = [rz(pi/2); tx(y); rz(-pi/2)];
end
