function r = ejecutar_simulacion
% Compara sin control, LQR ideal y LQR con saturacion dentro de la dinamica.
p = parametros_sistema;
K = sintonizacion_lqr(p);
x0 = [deg2rad(5); 0; 0; 0];
t = (0:0.001:6)';
opts = odeset('RelTol',1e-9,'AbsTol',1e-11,'MaxStep',0.001);
[~, xAbierto] = ode45(@(~,x) planta(x,0,p), t, x0, opts);
[~, xIdeal] = ode45(@(~,x) planta(x,-K*x,p), t, x0, opts);
[~, xLimitado] = ode45(@(~,x) planta(x,limitar(-K*x,p.tauMax),p), t, x0, opts);
r = table(t, rad2deg(xAbierto(:,1)), rad2deg(xIdeal(:,1)), ...
    rad2deg(xLimitado(:,1)), -xIdeal*K', limitar(-xLimitado*K',p.tauMax), ...
    xIdeal(:,4), xLimitado(:,4), 'VariableNames', ...
    {'t_s','abierto_deg','ideal_deg','limitado_deg','par_ideal_Nm', ...
    'par_limitado_Nm','rueda_ideal_rad_s','rueda_limitada_rad_s'});
end

function dx = planta(x, tau, p)
ddtheta = (p.Mgl*sin(x(1))-p.b*x(2)+p.bw*x(4)-tau)/p.Ip;
ddphi = (tau-p.bw*x(4))/p.Iw-ddtheta;
dx = [x(2);ddtheta;x(4);ddphi];
end

function y = limitar(x, limite)
y = min(max(x,-limite),limite);
end

