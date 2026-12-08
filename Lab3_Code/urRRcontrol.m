function [finalerr, hist] = urRRcontrol(gdesired, K, ur, type)
% URRRCONTROL  resolved-rate control to gdesired, -1 on failure

Tstep = 0.2;
vth = 0.002;
wth = 0.01;
sth = 0.01;
finalerr = -1;
hist = zeros(0, 4);

for k = 1:300
    q = ur.get_current_joints();
    gst = urFwdKin(q, type);
    xi = getXi(FINV(gdesired) * gst);
    J = urBodyJacobian(q, type);
    s = manipulability(J, 'sigmamin');
    hist(end+1, :) = [norm(xi(1:3)) norm(xi(4:6)) s norm(gst(1:3, 4) - gdesired(1:3, 4))];

    if hist(end, 1) < vth && hist(end, 2) < wth
        finalerr = 100 * hist(end, 4);
        return;
    end

    if s < sth
        warning('near singularity, abort');
        return;
    end

    dq = -K * Tstep * (J \ xi);
    dq = dq * min(1, 0.3 / max(abs(dq)));
    dt = max(0.3, max(abs(dq)) / 0.15);
    ur.move_joints(q + dq, dt);
    pause(dt);
end
end
