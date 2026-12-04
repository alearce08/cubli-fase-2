function [datos, resumen] = analizar_ensayo_real_cubo
% Importa los dos registros originales sin cambiar el tiempo de sus filas.
carpeta = fullfile(fileparts(mfilename('fullpath')), '..', 'Datos');
archivos = {'ensayo_real_cubo_5000Hz.csv','ensayo_kd_fijo_20261120_235058.csv'};
for i = 1:numel(archivos)
    datos{i} = readtable(fullfile(carpeta, archivos{i})); %#ok<AGROW>
    T = datos{i};
    assert(all(diff(T.t_ms)==20), 'El registro contiene un salto de tiempo.');
    [pico, indice] = max(abs(T.pfm_hz));
    filas(i) = struct('ensayo',string(archivos{i}), 'muestras',height(T), ...
        'primera_ms',T.t_ms(1),'ultima_ms',T.t_ms(end), ...
        'theta_final_deg',T.theta_deg(end),'pfm_pico_hz',pico, ...
        'primer_pico_ms',T.t_ms(indice)); %#ok<AGROW>
end
resumen = struct2table(filas);
end

