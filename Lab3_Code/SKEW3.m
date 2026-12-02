function S = SKEW3(x)
% SKEW3  3x1 vector to 3x3 skew matrix

S = [ 0    -x(3)  x(2);
      x(3)  0    -x(1);
     -x(2)  x(1)  0  ];
end
