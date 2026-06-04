function [T,T_all,Slist,M] = fk_poe_robotis(q)

[Slist,M] = poe_params_robotis();
[T,T_all] = fk_poe_from_params(q,Slist,M);
end
