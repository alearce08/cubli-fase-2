function K = sintonizacion_lqr(p)
% Polos de referencia obtenidos por LQR y ganancias por asignacion de polos.
Q = diag([250 10 1e-4 1]);
R = 50;
[~, ~, polos] = lqr(p.A, p.B, Q, R);
K = place(p.A, p.B, polos);
end

