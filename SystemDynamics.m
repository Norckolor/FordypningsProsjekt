function dxdt = SystemDynamics(t,x,K,parms)
    %% extract values from funciton input:
    n = 2;
    q = x(1:n);
    dq = x(n+1:2*n);

    Path_obj = parms.Path_obj;
    
    qr = @(s) Path_obj.qr(s);
    dqr = @(s) Path_obj.dqr(s);
    ddqr = @(s) Path_obj.ddqr(s);
    rho = @(s) Path_obj.rho(s);
    
    persistent x0;
    if isempty(x0)
        x0 = 0;
    end
    %% Projection:

    %%% with optimization: min (x-xr)'A(x-xr)
    A = @(s) eye(4);
    e_perp = @(s) [q-qr(s);
                   dq-dqr(s)];
    func = @(s) e_perp(s)'*A(s)*e_perp(s);

    opts = optimoptions('fminunc','Display','off');
    s = fminunc(func,x0,opts);
    x0 = s;

    %%% with integrator
    % s = x(5);

    %%% refrence calculated with s value 
    q_r = qr(s);
    dq_r = dqr(s);
    ddq_r = ddqr(s);

    %% controller
    e = q-q_r;
    de = dq-dq_r;
    e_trans = [e;de];
    u_transverse = K(s)*e_trans;
    u_nom = M(q_r,parms)*ddq_r + C(q_r,dq_r,parms)*dq_r + G(q_r,parms);
    
    %transverse controller:
    u = u_nom + u_transverse;

    %tracking controller:
    % u = M(q,parms)*ddq_r + C(q,dq,parms)*dq_r + G(q,parms) + u_transverse;

    %% dxdt
    dxdt(1:4) = f(x(1:4),u,parms);
    % dxdt(5) = rho(s); 
    dxdt = dxdt';
    t
end