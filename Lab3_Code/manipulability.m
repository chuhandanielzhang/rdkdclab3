function mu = manipulability(J, measure)
% MANIPULABILITY  sigmamin, detjac or invcond of J
% J:       6x6 Jacobian
% measure: 'sigmamin', 'detjac' or 'invcond'
% mu:      manipulability value (0 at a singularity)

s = svd(J);

switch measure
    case 'sigmamin'
        mu = min(s);              % smallest singular value
    case 'detjac'
        mu = det(J);              % determinant
    case 'invcond'
        mu = min(s) / max(s);     % inverse condition number
    otherwise
        error('measure must be sigmamin, detjac or invcond');
end
end
