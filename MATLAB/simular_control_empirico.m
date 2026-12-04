function r = simular_control_empirico(identificacion)
% PD discreto ilustrativo sobre TF 2. El firmware experimental usa PID.
if nargin == 0
    identificacion = identificacion_empirica;
end
Ts = identificacion.Ts;
planta = ss(tf(identificacion.sys_tf2));
[A,~,C,D] = ssdata(planta);
assert(all(D == 0) && size(A,1) == 2, 'Se espera una TF estrictamente propia de segundo orden.');
[Ad,Bd] = ssdata(c2d(planta,Ts,'zoh'));
t = (0:Ts:5)';
[y3,u3] = lazoPD(Ad,Bd,C,[C;C*A]\[deg2rad(3);0],Ts,numel(t));
[y7,u7] = lazoPD(Ad,Bd,C,[C;C*A]\[deg2rad(7);0],Ts,numel(t));
r = table(t,rad2deg(y3),rad2deg(y7),8000*u3,8000*u7,'VariableNames', ...
    {'t_s','theta3_deg','theta7_deg','pfm3_hz','pfm7_hz'});
end

function [y,u] = lazoPD(A,B,C,x,Ts,N)
Kp = 18;
Kd = 4.5;
y = zeros(N,1);
u = zeros(N,1);
thetaAnterior = C*x;
for k = 1:N
    theta = C*x;
    omega = (theta-thetaAnterior)/Ts;
    u(k) = max(-1,min(1,-Kp*theta-Kd*omega));
    y(k) = theta;
    x = A*x+B*u(k);
    thetaAnterior = theta;
end
end

