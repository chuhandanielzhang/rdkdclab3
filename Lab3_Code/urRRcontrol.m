function [finalerr, hist] = urRRcontrol(gdesired, K, ur, type)
% URRRCONTROL  resolved-rate control to gdesired, -1 on failure
% gdesired: 4x4 goal pose of tool0 in base_link
% K:        controller gain
% ur:       ur5_interface object
% type:     "ur5" or "ur5e"
% finalerr: final position error (cm), or -1 (singularity / no convergence)
% hist:     one row per step [|v| |w| sigma_min position error]

Tstep = 0.2;      % controller time step
vth = 0.002;      % stop when |v| < 2 mm
wth = 0.01;       % and |w| < 0.01 rad
sth = 0.01;       % abort when sigma_min < 0.01
finalerr = -1;
hist = zeros(0, 4);

for k = 1:300
    % current pose and error twist
    q = ur.get_current_joints();
    gst = urFwdKin(q, type);
    xi = getXi(FINV(gdesired) * gst);
    J = urBodyJacobian(q, type);
    s = manipulability(J, 'sigmamin');
    hist(end+1, :) = [norm(xi(1:3)) norm(xi(4:6)) s norm(gst(1:3, 4) - gdesired(1:3, 4))];

    % converged
    if hist(end, 1) < vth && hist(end, 2) < wth
        finalerr = 100 * hist(end, 4);
        return;
    end

    % near a singularity
    if s < sth
        warning('near singularity, abort');
        return;
    end

    % resolved-rate step, capped so joint speed stays below 0.25 rad/s
    dq = -K * Tstep * (J \ xi);
    dq = dq * min(1, 0.3 / max(abs(dq)));
    dt = max(0.3, max(abs(dq)) / 0.15);
    ur.move_joints(q + dq, dt);
    pause(dt);
end
end
