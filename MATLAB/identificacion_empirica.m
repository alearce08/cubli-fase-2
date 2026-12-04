function r = identificacion_empirica
% Comparacion de cinco modelos con el ensayo de 8000 Hz.
[ensayos, ~] = analizar_ensayo_real_cubo;
T = ensayos{2};
operacion = T(T.t_ms <= 2500,:);
Ts = 0.020;
u = detrend(double(operacion.pfm_hz)/8000,0);
y = detrend(deg2rad(operacion.theta_deg),0);
datos = iddata(y,u,Ts,'InputName','PFM_norm','InputUnit','pu', ...
    'OutputName','Theta','OutputUnit','rad');
nEst = round(0.70*height(operacion));
r.datos_est = datos(1:nEst);
r.datos_val = datos(nEst+1:end);
r.Ts = Ts;

optTf = tfestOptions('InitializeMethod','all','Display','off');
optSs = ssestOptions('OutputWeight',1,'Display','off');
r.sys_tf2 = tfest(r.datos_est,2,0,optTf);
r.sys_tf3 = tfest(r.datos_est,3,1,optTf);
r.sys_ss2 = ssest(r.datos_est,2,optSs);
r.sys_ss3 = ssest(r.datos_est,3,optSs);
r.sys_arx = arx(r.datos_est,[2 2 1]);
modelos = {r.sys_tf2,r.sys_tf3,r.sys_ss2,r.sys_ss3,r.sys_arx};
nombres = ["TF 2";"TF 3";"EE 2";"EE 3";"ARX(2,2,1)"];
ajusteEst = zeros(numel(modelos),1);
ajusteVal = ajusteEst;
rmse = ajusteEst;
for i = 1:numel(modelos)
    [~, ajusteEst(i)] = compare(r.datos_est,modelos{i});
    [salida, ajusteVal(i)] = compare(r.datos_val,modelos{i});
    rmse(i) = sqrt(mean(rad2deg(r.datos_val.y-salida.y).^2));
end
r.metricas = table(nombres,ajusteEst,ajusteVal,rmse,'VariableNames', ...
    {'modelo','ajuste_estimacion_pct','ajuste_validacion_pct','rmse_validacion_deg'});
prediccion = compare(r.datos_val,r.sys_tf2);
r.validacion = table(operacion.t_ms(nEst+1:end)/1000,rad2deg(r.datos_val.y), ...
    rad2deg(prediccion.y),'VariableNames',{'t_s','medido_deg','simulado_deg'});
end

