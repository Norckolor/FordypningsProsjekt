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
parms.rho = @(s) 2; %ds/dt
parms.drho = @(s) 0; %drho/ds

%% Generate path:
parms.Path_obj = MakePath(parms);

%% Save parameters for future use:
save("parms.mat","parms");
%% Make controller:
kp = -20; %it's da magic number
kd = -20;
K = @(s) [kp*ones(2,2), kd*ones(2,2)]; %transverse controller

% K = @(s) [kp*eye(2,2), kd*eye(2,2)]; %tracking controller
%% simulate:

dt = 0.01;
% x0 =    [-1;
%         1.8;
%         -1;
%         1];
start_disturbance = [0.1;0.1;-0.1;-0.1];
x0 = [parms.Path_obj.qr(0);
      parms.Path_obj.dqr(0)] + start_disturbance;

t = 0:dt:10;
opt = odeset('RelTol',1e-7);
disp('start sim');
tic
[~,y] = ode45(@(t,x) SystemDynamics(t,x,K,parms),t,x0,opt);
sim_time = toc;
disp(['end sim in ',num2str(sim_time),'s'])


%% plots and animation
show_animaiton = 0;
show_plots = 1;
s = 0:dt:4;

% y_ = zeros(length(s),2);
% for i = 1:length(s)
%     y_(i,:) = parms.Path_obj.qr(s(i))';
% end

if show_animaiton 
    animate2DOF(parms,y,dt, ...
                'Trace',true, ...
                'FigureName','2‑DOF Robot – sinusoid');
end

if show_plots
    plots(parms,y,dt,t)
end
%% stability
% setup needed A_cl:
xs = @(s) [parms.Path_obj.qr(s);
      parms.Path_obj.dqr(s)];
rho = @(s) parms.Path_obj.rho(s);
As = @(s) Df(xs(s),s,parms);
Bs = @(s) [0 0;
           0 0;
           inv(M(xs(s),parms))];

F = @(s) [parms.Path_obj.dh(s);
          parms.Path_obj.ddh(s)];
P = @(s) Dp(xs(s),s,eye(4),parms);
Eperp = @(s) eye(4) - F(s)*P(s);

Aperp = @(s) As(s) - ((F(s)*F(s)')/(F(s)'*F(s))) *(As(s)+As(s)');
Bperp = @(s) Eperp(s) * Bs(s);
A_cl = @(s) Aperp(s) + Bperp(s)*K(s);

% Define optimization varaibles
s = @(s_bar) s_bar*4;
l = 100; 
s_bar = 0:1/l:1;
N = length(s_bar);

b_in = @(t,i,order) nchoosek(order,i)*(t^i)*(1-t)^(order-i);

L0 = sdpvar(4,4,'symmetric');
L1 = sdpvar(4,4,'symmetric');
L2 = sdpvar(4,4,'symmetric');
L = @(t) b_in(t,0,2)*L0 + b_in(t,1,2)*L1 + b_in(t,2,2)*L2;
dL = @(t) 2*( b_in(t,0,1)*(L1 - L0) + b_in(t,1,1)*(L2-L1) );

Q0 = sdpvar(4,4,'symmetric');
Q1 = sdpvar(4,4,'symmetric');
Q2 = sdpvar(4,4,'symmetric');
Q = @(t) b_in(t,0,2)*Q0 + b_in(t,1,2)*Q1 + b_in(t,2,2)*Q2;

% K0 = sdpvar(2,4);
% K1 = sdpvar(2,4);
% K2 = sdpvar(2,4);
% K_ = @(t) b_in(t,0,2)*K0 + b_in(t,1,2)*K1 + b_in(t,2,2)*K2;

stab = @(sb) ( rho(s(sb))*dL(sb) + A_cl(s(sb))'*L(sb) + L(sb)*A_cl(s(sb)) + Q(sb) );

constraints = [];
obj = 0;
for j = 1:N
    constraints = [constraints, ...
        Q(s_bar(j)) >= 1e-4*eye(4), ...
        L(s_bar(j)) >= 1e-4*eye(4), ...
        L(s_bar(j)) <= 1e8*eye(4), ...
        Q(s_bar(j)) <= 1e8*eye(4), ...
        stab(s_bar(j)) <= -1e-4*eye(4) ];
    obj = obj + trace(Q(s_bar(j))) + trace(L(s_bar(j)));
end

ops = sdpsettings('verbose', 0);
ops = sdpsettings(ops, 'solver','mosek');

sol = optimize(constraints,-obj,ops);


sb = 0:0.01:1;
LHS =  @(s) value(stab(s));
LHS_v = zeros(4,4,length(sb));
LHS_eig_v = zeros(4,length(sb));
LHS_sym = @(s) (LHS(s) + LHS(s)')/2;

Q_ = @(s) value(Q(s));
Q_eig_v = zeros(4,length(sb));

L_ = @(s) value(L(s));
L_eig_v = zeros(4,length(sb));

Bperp_v = zeros(4,4,length(sb));
Aperp_v = zeros(4,4,length(sb));
Acl_v = zeros(4,4,length(sb));
for i = 1:length(sb)
    Acl_v(:,:,i) = A_cl(4*sb(i));
    Aperp_v(:,:,i) = Aperp(4*sb(i));
    Bperp_v(:,:,i) = Bperp(4*sb(i))*K(4*sb(i));
    LHS_v(:,:,i) = LHS(sb(i));
    LHS_eig_v(:,i) = eig(LHS_sym(sb(i))); 
    Q_eig_v(:,i) = eig(Q_(sb(i))); 
    L_eig_v(:,i) = eig(L_(sb(i))); 
end



figure('Name', 'Eigenvalues')
sgtitle('Eigenvalues')
for j = 1:4
    
    % Q eigenvalues
    subplot(4,3,3*j-2)
    plot(sb, Q_eig_v(j,:))
    xlabel('$\bar{s}$', 'Interpreter', 'latex')
    ylabel(['$\lambda_',num2str(j),'$'],'Interpreter', 'latex', 'Rotation', 0)
    
    if j == 1
        title('Q', 'FontWeight', 'bold')
    end
    grid on
    
    % L eigenvalues
    subplot(4,3,3*j-1)
    plot(sb, L_eig_v(j,:))
    xlabel('$\bar{s}$', 'Interpreter', 'latex')
    ylabel(['$\lambda_',num2str(j),'$'],'Interpreter', 'latex', 'Rotation', 0)
    
    if j == 1
        title('L', 'FontWeight', 'bold')
    end
    grid on
    
    % Vdot eigenvalues
    subplot(4,3,3*j)
    plot(sb, LHS_eig_v(j,:))
    xlabel('$\bar{s}$', 'Interpreter', 'latex')
    ylabel(['$\lambda_',num2str(j),'$'],'Interpreter', 'latex', 'Rotation', 0)
    
    if j == 1
        title('$\dot{V}_{sym}$', 'Interpreter', 'latex', 'FontWeight', 'bold')
    end
    grid on
end
% figure Name 'Aperp'
% i = 1;
% for j = 1:4
%     for k = 1:4
%         data = squeeze(Aperp_v(j,k,:));
%         subplot(4,4,i)
%         plot(sb,data)
%         i = i+1;
%     end
% end
% 
% figure Name 'BsK'
% i = 1;
% for j = 1:4
%     for k = 1:4
%         data = squeeze(Bperp_v(j,k,:));
%         subplot(4,4,i)
%         plot(sb,data)
%         i = i+1;
%     end
% end
% 
% figure Name 'Acl'
% i = 1;
% for j = 1:4
%     for k = 1:4
%         data = squeeze(Acl_v(j,k,:));
%         subplot(4,4,i)
%         plot(sb,data)
%         i = i+1;
%     end
% end
% 