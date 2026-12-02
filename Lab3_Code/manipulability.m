function mu = manipulability(J, measure)
% MANIPULABILITY  sigmamin, detjac or invcond of J

s = svd(J);

switch measure
    case 'sigmamin'
        mu = min(s);
    case 'detjac'
        mu = det(J);
    case 'invcond'
        mu = min(s) / max(s);
    otherwise
        error('measure must be sigmamin, detjac or invcond');
end
end
