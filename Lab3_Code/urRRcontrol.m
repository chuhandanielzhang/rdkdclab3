function finalerr = urRRcontrol(gdesired, K, ur, type)
% URRRCONTROL  resolved-rate control to gdesired, -1 on failure

Tstep = 0.2;
vth = 0.002;
wth = 0.01;
sth = 0.01;

for k = 1:300
    q = ur.get_current_joints();
    gst = urFwdKin(q, type);
    xi = getXi(FINV(gdesired) * gst);

    if norm(xi(1:3)) < vth && norm(xi(4:6)) < wth
        finalerr = 100 * norm(gst(1:3, 4) - gdesired(1:3, 4));
        return;
    end

    J = urBodyJacobian(q, type);
    if manipulability(J, 'sigmamin') < sth
        warning('near singularity, abort');
        finalerr = -1;
        return;
    end

    dq = -K * Tstep * (J \ xi);
    dq = dq * min(1, 0.3 / max(abs(dq)));
    dt = max(0.3, max(abs(dq)) / 0.15);
    ur.move_joints(q + dq, dt);
    pause(dt);
end

finalerr = -1;
end
