function r = reproducir_fase2(carpeta, mostrar)
% Ejecutar desde MATLAB: r = reproducir_fase2;
% Usar mostrar=false para guardar resultados sin abrir ventanas.
if nargin < 1 || isempty(carpeta)
    carpeta = fullfile(fileparts(mfilename('fullpath')),'Resultados');
end
if nargin < 2
    mostrar = true;
end
if ~isfolder(carpeta)
    mkdir(carpeta);
end
[r.ensayos,r.resumen] = analizar_ensayo_real_cubo;
r.teorico = ejecutar_simulacion;
r.empirico = identificacion_empirica;
r.pd = simular_control_empirico(r.empirico);
writetable(r.teorico,fullfile(carpeta,'simulacion_teorica.csv'));
writetable(r.resumen,fullfile(carpeta,'resumen_ensayos.csv'));
writetable(r.empirico.metricas,fullfile(carpeta,'comparacion_modelos.csv'));
writetable(r.empirico.validacion,fullfile(carpeta,'validacion_empirica.csv'));
writetable(r.pd,fullfile(carpeta,'simulacion_pd_empirico.csv'));
modelo = r.empirico;
save(fullfile(carpeta,'modelo_empirico_R2026a.mat'),'-struct','modelo');
disp(r.resumen);
disp(r.empirico.metricas);
if mostrar
    graficar(r);
end
end

function graficar(r)
s = r.teorico;
figure('Name','Cubli: simulacion teorica','Color','w');
tiledlayout(3,1);
nexttile; plot(s.t_s,s.abierto_deg); xlim([0 .14]); ylim([0 36]); grid on;
ylabel('Angulo (deg)'); title('Inclinacion sin control');
nexttile; plot(s.t_s,[s.ideal_deg,s.limitado_deg]); xlim([0 .65]); grid on;
yline(-.5,':'); ylabel('Angulo (deg)'); legend('LQR ideal','LQR limitado');
nexttile; plot(s.t_s,[s.par_ideal_Nm,s.par_limitado_Nm]); xlim([0 .05]); grid on;
xlabel('Tiempo (s)'); ylabel('Par (N m)');
figure('Name','Cubli: ensayos PID','Color','w');
tiledlayout(3,1);
campos = {'theta_deg','omega_dps','pfm_hz'};
unidades = {'Angulo (deg)','Giro (deg/s)','PFM (Hz)'};
for i = 1:numel(campos)
    nexttile; hold on;
    for j = 1:numel(r.ensayos)
        T = r.ensayos{j};
        plot(T.t_ms/1000,T.(campos{i}));
    end
    grid on; ylabel(unidades{i});
end
legend('Fase 2: 5000 Hz','Historico: 8000 Hz'); xlabel('Tiempo desde armado (s)');
v = r.empirico.validacion;
figure('Name','Cubli: validacion y PD simulado','Color','w');
tiledlayout(3,1);
nexttile; plot(v.t_s,[v.medido_deg,v.simulado_deg]); grid on;
ylabel('Angulo (deg)'); legend('Medido','TF 2'); title('Tramo reservado');
nexttile; plot(r.pd.t_s,[r.pd.theta3_deg,r.pd.theta7_deg]); grid on;
ylabel('Angulo (deg)'); legend('Inicial 3 deg','Inicial 7 deg');
nexttile; plot(r.pd.t_s,[r.pd.pfm3_hz,r.pd.pfm7_hz]); grid on;
xlabel('Tiempo (s)'); ylabel('PFM (Hz)');
end

