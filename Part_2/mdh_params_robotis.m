function rows = mdh_params_robotis()

rows = [];

rows = [rows; tz(0.126); rz_joint(1)];
rows = [rows; tz(0.033); ry_joint(2)];
rows = [rows; tx(0.030); tz(0.264); ry_joint(3)];
rows = [rows; tx(0.195); tz(0.030); rx_joint(4)];
rows = [rows; tx(0.063); ry_joint(5)];
rows = [rows; tx(0.123); rx_joint(6)];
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

function rows = ry(theta)
rows = [rx(-pi/2); rz(theta); rx(pi/2)];
end

function rows = ry_joint(q_idx)
rows = [rx(-pi/2); rz_joint(q_idx); rx(pi/2)];
end

function rows = rx_joint(q_idx)
rows = [ry(pi/2); rz_joint(q_idx); ry(-pi/2)];
end
