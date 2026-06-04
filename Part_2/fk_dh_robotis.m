function [T,T_all,rows] = fk_dh_robotis(q)

rows = mdh_params_robotis();
[T,T_all] = fk_dh_from_rows(q,rows);
end
