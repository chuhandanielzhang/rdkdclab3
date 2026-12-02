function gi = FINV(g)
% FINV  inverse of 4x4 transform (no inv())
% g = [R p; 0 1] -> gi = [R' -R'p; 0 1]

R = g(1:3, 1:3);
p = g(1:3, 4);

gi = [R' -R' * p;
      0 0 0 1];
end
