function [T,T_all] = fk_poe_from_params(q,Slist,M)

T = eye(4);
T_all = zeros(4,4,length(q));

for idx = 1:length(q)
    T = T * twist_exp(Slist(:,idx),q(idx));
    T_all(:,:,idx) = T * M;
end

T = T * M;
end
