function p = parametros_sistema
% Parametros teoricos de Fase 1. No corresponden a mediciones del prototipo.
p.g = 9.81;
p.mp = 0.40;
p.mw = 0.15;
p.l = 0.15;
p.Ip = 2.00e-3;
p.Iw = 1.25e-4;
p.b = 0;
p.bw = 1.06e-5;
p.Mgl = (p.mp+p.mw)*p.g*p.l;
p.tauMax = 0.50;
alpha = 1/p.Iw + 1/p.Ip;
p.A = [0 1 0 0; p.Mgl/p.Ip -p.b/p.Ip 0 p.bw/p.Ip; ...
       0 0 0 1; -p.Mgl/p.Ip p.b/p.Ip 0 -alpha*p.bw];
p.B = [0; -1/p.Ip; 0; alpha];
end

