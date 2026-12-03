clc;clear;
%% add Paths:
addpath Robot_2DOF
addpath Pathplanning
addpath PlotsAndAnimations
addpath GeneratePath
addpath Kontroller_info
%% set system paramters:
parms.J1 = 2;
parms.J2 = 2;
parms.L1 = 1;
parms.L2 = 1;
parms.m1 = 2;
parms.m2 = 2;
parms.g = 9.81;
parms.rho = @(s) 1; %ds/dt
parms.drho = @(s) 0; %drho/ds

%% Generate path:
parms.Path_obj = MakePath(parms);

%% Save parameters for future use:
save("parms.mat","parms");
%% Make controller:
tic
%[K,Rfun,Info,C0v,Civ,Div] = MakeController(parms);
% save("Kontroller_info\K.mat","K")
% save("Kontroller_info\Rfun.mat","Rfun")
% save("Kontroller_info\info.mat","Info")
% save("Kontroller_info\C0v.mat","C0v")
% save("Kontroller_info\Civ.mat","Civ")
% save("Kontroller_info\Div.mat","Div")
%load("Kontroller_info\K.mat"); %made with order = 50, l = 100,kappa = 1, Q = eye(n),Gamma = eye(m), took ca 1h 30min to run (a few min more, no reason to count it)
kp = -20;
kd = -20;
K = @(s) [kp*eye(2), kd*eye(2)];
toc
%% simulate:

dt = 0.01;
% x0 =    [1.2;
%         2.4;
%         -1.2;
%         0];
start_disturbance = [0.1;0.1;-0.1;-0.1];
x0 = [parms.Path_obj.qr(0);
      parms.Path_obj.dqr(0)] + start_disturbance;

t = 0:dt:10;
%opt = odeset('RelTol',1e-7);
disp('start sim');
tic
[~,y] = ode45(@(t,x) SystemDynamics(t,x,K,parms),t,x0);
sim_time = toc;
disp(['end sim in ',num2str(sim_time),'s'])


%% plots and animation
show_animaiton = 0;
show_plots = 1;

if show_animaiton 
    animate2DOF(parms,y,dt, ...
                'Trace',true, ...
                'FigureName','2‑DOF Robot – sinusoid');
end

if show_plots
    plots(parms,y,dt,t)
end

%% stability
%load("Kontroller_info\Rfun.mat");
xs = @(s) [parms.Path_obj.qr(s);
      parms.Path_obj.dqr(s)];
rho = @(s) parms.Path_obj.rho(s);
A = eye(4);
As = @(s) Df(xs(s),s,parms);
Bs = @(s) [0 0;
           0 0;
           inv(M(xs(s),parms))];

F = @(s) [parms.Path_obj.dh(s);
          parms.Path_obj.ddh(s)];
P = @(s) Dp(xs(s),s,A,parms);
Eperp = @(s) eye(4) - F(s)*P(s);
f_ = @(s) F(s)*parms.Path_obj.rho(s);
Acl = @(s) As(s) + Bs(s)*K(s);

Aperp = @(s) As(s) - ((f_(s)*f_(s)')/(f_(s)'*A*f_(s))) *(A*As(s)+As(s)'*A);
Bperp = @(s) Eperp(s) * Bs(s);
s = @(s_bar) s_bar*4;
l = 100; 
s_bar = 0:1/l:1;

b_in = @(t,i,order) nchoosek(order,i)*(t^i)*(1-t)^(order-i);

L0 = sdpvar(4,4);
L1 = sdpvar(4,4);
L2 = sdpvar(4,4);
L = @(t) b_in(t,0,2)*L0 + b_in(t,1,2)*L1 + b_in(t,2,2)*L2;
dL = @(t) 2*( b_in(t,0,1)*(L1 - L0) + b_in(t,1,1)*(L2-L1) );


Q0 = sdpvar(4,4);
Q1 = sdpvar(4,4);
Q2 = sdpvar(4,4);
Q = @(t) b_in(t,0,2)*Q0 + b_in(t,1,2)*Q1 + b_in(t,2,2)*Q2;

N = length(s_bar);
stab = @(sb) Eperp(s(sb))'*( rho(s(sb))*dL(sb) + Acl(s(sb))'*L(sb) + L(sb)*Acl(s(sb)) + Q(sb) )*Eperp(s(sb));

constraints = [];
obj = 0;
for j = 1:N
    constraints = [constraints, ...
        Q(s_bar(j)) >= 1e-8*eye(4), ...
        L(s_bar(j)) >= 1e-8*eye(4), ...
        Q(s_bar(j)) <= 1e8*eye(4), ...
        L(s_bar(j)) <= 1e8*eye(4), ...
        stab(s_bar(j)) <= 0 ];
    obj = obj + trace(Q(s_bar(j))) + 10*trace(L(s_bar(j)));
end

ops = sdpsettings('verbose', 0);
ops = sdpsettings(ops, 'solver','mosek');

sol = optimize(constraints,-obj,ops);


stab_vals = cell(1,N);
stab_norm = zeros(1,N);
for j = 1:N
    S = value(stab(s_bar(j)));   % 4x4 numeric
    stab_vals{j} = S;
    stab_norm(j) = norm(S, 'fro');
end
max(stab_norm)    % should be ~1e-8 or smaller (equality residual)

sb = 0:0.01:1;
LHS =  @(s) value(stab(s));
LHS_v = zeros(4,4,length(sb));
norm_v = zeros(1,length(sb));
for i = 1:length(sb)
    LHS_v(:,:,i) = LHS(sb(i));
    norm_v(i) = norm(LHS(sb(i))); 
end
figure Name 'something'
plot(sb,norm_v);

figure Name 'PrjPRDE'
i = 1;
for j = 1:4
    for k = 1:4
    data = squeeze(LHS_v(j,k,:));
    subplot(4,4,i)
    plot(sb,data)
    i = i+1;
    end
end


% Q = @(s) eye(4) + 1*Rfun(s) + Rfun(s)*Bperp(s)*eye(2)*Bperp(s)'*Rfun(s);
% rho = @(s) parms.Path_obj.rho(s);
% 
% R_old = Rfun(0);
% dh = 0.01;
% s = 0:dh:4;
% LHS_v = zeros(4,4,length(s));
% for i = 1:length(s)
%     dRfun = (Rfun(s(i)) - R_old)/dh;
% 
%     LHS_v(:,:,i) = Eperp(s(i))'*( rho(s(i))*dRfun + Aperp(s(i))'*Rfun(s(i)) + Rfun(s(i))*Aperp(s(i)) + eye(4) + 0*Rfun(s(i)) - Rfun(s(i))*Bperp(s(i))*eye(2)*Bperp(s(i))'*Rfun(s(i)) )*Eperp(s(i));
% 
%     R_old = Rfun(s(i));
% end
% figure Name 'PrjPRDE'
% i = 1;
% for j = 1:4
%     for k = 1:4
%     data = squeeze(LHS_v(j,k,:));
%     subplot(4,4,i)
%     plot(s,data)
%     i = i+1;
%     end
% end