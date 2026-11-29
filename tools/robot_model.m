g = 9.81;

M = 645e-3;
m = 70e-3;
r = 32.5e-3;

Mk = 220e-3;
yk = 110e-3;
Ms = 2 * 180e-3;
ys = 8e-3;
Mb = 52e-3;
yb = 177e-3;

l = (Ms * ys + Mk * yk + Mb * yb)/M;

hk = 132e-3;
dk = 89e-3;

Ik = 1/12 * Mk * (hk^2 + dk^2);

Ib = Ik + Mk * (yk - l)^2 + Mb * (yb - l)^2 + Ms * (ys - l)^2;


Iw = 1/2 * m * r^2;

a = M + m + Iw/r^2;
b = M * l;
J = M * l^2 + Ib;


R = 14.8;
n = 18.75;
k = 0.0191;
 

alpha = 2*n*k/R;
Beta = 2*n*n*k*k/R;

delta = a * J - b^2;

p = J/r + b;
q = a + b/r;


A = [0, 1, 0, 0; 0, -Beta*p/(r * delta), - b^2 * g/delta, Beta*p/delta;0, 0, 0, 1; 0, Beta*q/(r * delta), a * b * g/delta, -Beta * q/delta];
B = [0; alpha * p/delta; 0; -alpha *q/delta];



Q = diag([200, 5, 500, 20]);
R_u = 20;

[K, S, poles] = lqr(A, B, Q, R_u);


fprintf('.k = { %.3ff, %.3ff, %.3ff, %.3ff },\n', K);