function []= longitudinal_dynamics(file_name,aircraft)

load(file_name);

X_tu=0;
theta1=0;
Z_alphadot=0;
Z_q=0;
M_tu=0;
M_talpha=0;
A=[X_u+X_tu X_alpha -g*cosd(theta1) 0;
    Z_u/(U1-Z_alphadot) Z_alpha/(U1-Z_alphadot) -g*sind(theta1)/(U1-Z_alphadot) (Z_q+U1)/(U1-Z_alphadot);
    0 0 0 1;
    M_u+M_tu+(M_alphadot*Z_u)/(U1-Z_alphadot) M_alpha+M_talpha+(M_alphadot*Z_alpha)/(U1-Z_alphadot) 0 M_q+M_alphadot*(Z_q+U1)/(U1-Z_alphadot)];

B=[X_de; Z_de/(U1-Z_alphadot); 0 ; M_de+M_alphadot*Z_de/(U1-Z_alphadot)];

C=eye(4);

D=zeros(4,1);

[num,den]=ss2tf(A,B,C,D);

U_de = tf(num(1,:),den); % Transfer function from de to U
alpha_de = tf(num(2,:),den); % Transfer function from de to alpha
theta_de = tf(num(3,:),den); % Transfer function from de to theta
q_de = tf(num(4,:),den); % Transfer function from de to q

figure
subplot(221)
step(U_de,'r') % Step response of U for a step de input
title('')
xlabel('Time, s')
ylabel('Forward Velocity U ft/s')
subplot(222)
step(alpha_de,'k') % Step response of alpha for a step de input
title('')
xlabel('Time, s')
ylabel('Angle of attack \alpha rad')
subplot(223)
step(theta_de,'b') % Step response of theta for a step de input
title('')
xlabel('Time, s')
ylabel('Pitch Angle \theta rad')
subplot(224)
step(q_de,'m') % Step response of q for a step de input
title('')
xlabel('Time, s')
ylabel('Pitch Rate q rad/s')
a = axes;
t1 = title(sprintf('STEP RESPONSE \n Longitudinal Dynamics of %s',aircraft));
a.Visible = 'off'; % set(a,'Visible','off');
t1.Visible = 'on'; % set(t1,'Visible','on');








