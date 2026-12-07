function D = BuildDifferenceMatrix(N, order)
%BUILDDIFFERENCEMATRIX  Finite-difference matrix of given order.
if order == 2
    D = sparse(N-2,N);
    for i = 1:N-2
        D(i,i) = 1; D(i,i+1) = -2; D(i,i+2) = 1;
    end
elseif order == 3
    D = sparse(N-3,N);
    for i = 1:N-3
        D(i,i) = -1; D(i,i+1) = 3; D(i,i+2) = -3; D(i,i+3) = 1;
    end
else
    error('Only second- and third-order difference matrices are supported.');
end
end
