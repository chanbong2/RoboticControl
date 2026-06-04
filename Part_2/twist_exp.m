function T = twist_exp(S,theta)

w = S(1:3);
v = S(4:6);
wn = norm(w);

if wn < eps
    R = eye(3);
    p = v * theta;
else
    w = w / wn;
    v = v / wn;
    theta = theta * wn;

    w_hat = skew3(w);
    R = eye(3) + sin(theta)*w_hat + (1-cos(theta))*(w_hat*w_hat);
    G = eye(3)*theta + (1-cos(theta))*w_hat + (theta-sin(theta))*(w_hat*w_hat);
    p = G * v;
end

T = [R, p; 0 0 0 1];
end
