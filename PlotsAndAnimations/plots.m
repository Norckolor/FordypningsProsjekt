function plots(parms,y,dt,t)
    %% calculate vales for plots
    Path_obj = parms.Path_obj;
    n = Path_obj.dofs;
    ds = dt;
    qr = @(s) Path_obj.qr(s);
    dqr = @(s) Path_obj.dqr(s);
    ddqr = @(s) Path_obj.ddqr(s);
    
    s = 0:0.01:4;
    q = zeros(n,length(s));
    dq = zeros(n,length(s));
    ddq = zeros(n,length(s));
    Jerk = zeros(n,length(s));
    
    
    ddq_last = zeros(n,1);
    for k = 1:length(s)
        q(:,k) = qr(s(k));
        dq(:,k) = dqr(s(k));
        ddq(:,k) = ddqr(s(k));
        Jerk(:,k) = (ddq(:,k) - ddq_last)/ds;
        ddq_last = ddq(:,k);
    end
    
    %% phase plane
    %%% plot phase planes:
    figure name 'q_1 trajectory'
    hold on
    grid on
    title('Planed trajectory $q_1$',Interpreter='latex')
    plot(q(1,:),dq(1,:),LineWidth=1.5);
    xlabel('\(q_1\)','Interpreter','latex');
    ylabel('\(\dot{q}_1\)','Interpreter','latex',Rotation=0);
    hold off
    
    figure name 'q_2 trajectory'
    hold on
    grid on
    title('Planed trajectory $q_2$',Interpreter='latex')
    plot(q(2,:),dq(2,:),LineWidth=1.5);
    xlabel('\(q_2\)','Interpreter','latex');
    ylabel('\(\dot{q}_2\)','Interpreter','latex',Rotation=0);
    hold off
    
    %% desired orbits
    %%% plot orbit qr in state space
    figure name 'qr orbit in state space'
    q_mid = Path_obj.qr_mid;
    hold on
    grid on
    title('orbit in q_1, q_2 space')
    plot(q(1,:),q(2,:),LineWidth=1.5);
    plot(q_mid(1),q_mid(2),'p')
    p0 = qr(0);
    p1 = qr(1);
    p2 = qr(2);
    p3 = qr(3);
    p4 = qr(4);
    plot(p0(1),p0(2),'p')
    plot(p1(1),p1(2),'p')
    plot(p2(1),p2(2),'p')
    plot(p3(1),p3(2),'p')
    plot(p4(1),p4(2),'p')
    xlabel('\(q_1\)','Interpreter','latex');
    ylabel('\(q_2\)','Interpreter','latex',Rotation=0);
    hold off
    
    %%% plot orbit dqr in state space
    figure name 'dqr orbit in state space'
    q_mid = Path_obj.qr_mid;
    hold on
    grid on
    title('orbit in q_1, q_2 space')
    plot(dq(1,:),dq(2,:),LineWidth=1.5);
    p0 = dqr(0);
    p1 = dqr(1);
    p2 = dqr(2);
    p3 = dqr(3);
    p4 = dqr(4);
    plot(p0(1),p0(2),'p')
    plot(p1(1),p1(2),'p')
    plot(p2(1),p2(2),'p')
    plot(p3(1),p3(2),'p')
    plot(p4(1),p4(2),'p')
    xlabel('\(q_1\)','Interpreter','latex');
    ylabel('\(q_2\)','Interpreter','latex',Rotation=0);
    hold off
    
    %%% plot orbit ddqr in state space
    figure name 'ddqr orbit in state space'
    hold on
    grid on
    title ('desired path ddq')
    plot(ddq(1,:),ddq(2,:),LineWidth=2.5);
    plot(ddq(1,1),ddq(2,1),'p')
    xlabel('\(\ddot{q}_1\)','Interpreter','latex');
    ylabel('\(\ddot{q}_2\)','Interpreter','latex',Rotation=0);
    hold off
    
    %% actual path taken
    %%% plot desired path and actual path
    figure name 'phase plane q1'
    hold on
    grid on
    title ('Phase plane q_1',Interpreter='latex')
    plot(q(1,:),dq(1,:),LineWidth=2.5,LineStyle='--');
    plot(y(:,1),y(:,3),LineWidth=1.5);
    plot(q(1,1),dq(1,1),'p')
    plot(q(1,2/dt),dq(1,2/dt),'p')
    plot(q(1,3/dt),dq(1,3/dt),'p') 
    plot(q(1,4/dt),dq(1,4/dt),'p') 
    plot(y(1,1),y(1,3),'p')
    xlabel('\(q_1\)','Interpreter','latex');
    ylabel('\(\dot{q}_1\)','Interpreter','latex',Rotation=0);
    hold off
    
    %%% plot desired path and actual path dq
    figure name 'phase plane q2'
    hold on
    grid on
    title ('Phase plane q_2',Interpreter='latex')
    plot(q(2,:),dq(2,:),LineWidth=2.5,LineStyle='--');
    plot(y(:,2),y(:,4),LineWidth=1.5);
    plot(q(2,1),dq(2,1),'p')
    plot(q(2,2/dt),dq(2,2/dt),'p')
    plot(q(2,3/dt),dq(2,3/dt),'p') 
    plot(q(2,4/dt),dq(2,4/dt),'p') 
    plot(y(1,2),y(1,4),'p')
    xlabel('\(q_2\)','Interpreter','latex');
    ylabel('\(\dot{q}_2\)','Interpreter','latex',Rotation=0);
    hold off
    
    %% desired paths in s
    %%% plot desired path q in s
    figure name 'desired path q in s'
    hold on
    grid on
    title ('desired path q')
    plot(s,q(1,:),LineWidth=2.5);
    plot(s,q(2,:),LineWidth=2.5);
    legend('\(q_1\)','\(q_2\)',Interpreter='latex')
    xlabel('s');
    ylabel('\(q_2\)','Interpreter','latex',Rotation=0);
    hold off
    
    %%% plot desired path dq in s
    figure name 'desired path dq in s'
    hold on
    grid on
    title ('desired path dq')
    plot(s,dq(1,:),LineWidth=2.5);
    plot(s,dq(2,:),LineWidth=2.5);
    legend('\(q_1\) velocity','\(q_2\) velocity',Interpreter='latex')
    xlabel('s');
    ylabel('\(\dot{q}_2\)','Interpreter','latex',Rotation=0);
    hold off
    
    
    %%% plot desired path ddq in s
    figure name 'desired path ddq in s'
    hold on
    grid on
    title ('desired path ddq')
    plot(s,ddq(1,:),LineWidth=2.5);
    plot(s,ddq(2,:),LineWidth=2.5);
    legend('\(q_1\) acceleration','\(q_2\) acceleration',Interpreter='latex')
    xlabel('s');
    ylabel('\(\ddot{q}_2\)','Interpreter','latex',Rotation=0);
    hold off
    
    %%% plot desired path jerk in s
    figure name 'desired path jerk in s'
    hold on
    grid on
    title ('desired path jerk')
    plot(s,Jerk(1,:),LineWidth=2.5);
    plot(s,Jerk(2,:),LineWidth=2.5);
    legend('\(q_1\) jerk','\(q_2\) jerk',Interpreter='latex')
    xlabel('s');
    ylabel('\(q^{(3)}_2\)','Interpreter','latex',Rotation=0);
    hold off
end