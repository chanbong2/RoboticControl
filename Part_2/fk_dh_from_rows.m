function [T,T_all] = fk_dh_from_rows(q,rows)

T = eye(4);
T_all = zeros(4,4,size(rows,1));

for row_idx = 1:size(rows,1)
    a = rows(row_idx,1);
    alpha = rows(row_idx,2);
    d = rows(row_idx,3);
    theta = rows(row_idx,4);
    q_idx = rows(row_idx,5);

    if q_idx > 0
        theta = theta + q(q_idx);
    end

    T = T * dh_transform(a,alpha,d,theta);
    T_all(:,:,row_idx) = T;
end
end
