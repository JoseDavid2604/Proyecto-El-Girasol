function motores = modelo_motores(p)
%MODELO_MOTORES Construye los modelos continuos y discretos de PAN y TILT.
%
% Esta version NO requiere Control System Toolbox.
% Utiliza una realizacion canonica de espacio de estados y discretizacion
% ZOH mediante la exponencial de una matriz aumentada (expm), disponible
% en MATLAB base.
%
% Cada eje se modela como:
%   G(s) = b0/(s^2 + a1*s + a0)
%
% Estado por eje: x = [theta; theta_dot].
% Salida: posicion angular theta [rad].
% Entrada: referencia angular al servo [rad].

% Coeficientes de los modelos identificados experimentalmente.
bPan = p.motor.PAN.num;
aPan = p.motor.PAN.den(:).';
bTilt = p.motor.TILT.num;
aTilt = p.motor.TILT.den(:).';

% Validar que los denominadores sean de segundo orden.
if numel(aPan) ~= 3 || numel(aTilt) ~= 3
    error('Los modelos PAN y TILT deben tener denominadores de segundo orden.');
end
if any(~isfinite([bPan, aPan, bTilt, aTilt])) || ...
        aPan(1) == 0 || aTilt(1) == 0
    error('Los coeficientes de los modelos de motores no son validos.');
end

% Normalizar los denominadores para que el primer coeficiente sea uno.
aPan = aPan/aPan(1);
bPan = bPan/aPan(1);
aTilt = aTilt/aTilt(1);
bTilt = bTilt/aTilt(1);

% Realizacion en espacio de estados para los dos motores independientes.
% Orden de estados: [theta_PAN; omega_PAN; theta_TILT; omega_TILT].
Ac = [0,       1,       0,        0; ...
     -aPan(3), -aPan(2), 0,        0; ...
      0,       0,       0,        1; ...
      0,       0,      -aTilt(3), -aTilt(2)];

Bc = [0,     0; ...
      bPan,  0; ...
      0,     0; ...
      0,     bTilt];

Cc = [1, 0, 0, 0; ...
      0, 0, 1, 0];

Dc = zeros(2,2);

% Discretizacion exacta ZOH mediante exponencial matricial.
% expm([A B; 0 0]*Tm) = [Ad Bd; 0 I].
nx = size(Ac,1);
nu = size(Bc,2);
Maug = [Ac, Bc; zeros(nu,nx+nu)];
Md = expm(Maug*p.Tm);

Ad = Md(1:nx,1:nx);
Bd = Md(1:nx,nx+1:nx+nu);
Cd = Cc;
Dd = Dc;

% Verificaciones numericas basicas.
if any(~isfinite(Ad(:))) || any(~isfinite(Bd(:))) || ...
        any(~isfinite(Cd(:))) || any(~isfinite(Dd(:)))
    error('La discretizacion ZOH produjo matrices no finitas.');
end
if max(abs(eig(Ad))) >= 1
    warning('Un modelo de motor discretizado no es asintoticamente estable.');
end

% Guardar coeficientes y matrices para los otros modulos.
motores.Gpan.num = bPan;
motores.Gpan.den = aPan;
motores.Gtilt.num = bTilt;
motores.Gtilt.den = aTilt;

motores.Ac = Ac;
motores.Bc = Bc;
motores.Cc = Cc;
motores.Dc = Dc;

motores.Ad = Ad;
motores.Bd = Bd;
motores.Cd = Cd;
motores.Dd = Dd;

motores.nx = nx;
motores.nu = nu;
motores.ny = size(Cd,1);
motores.sampleTime = p.Tm;
motores.polesContinuous = eig(Ac);
motores.polesDiscrete = eig(Ad);

% Ganancias estaticas individuales: K = -C*A^(-1)*B + D.
motores.staticGain = -Cc*(Ac\Bc) + Dc;

end
