function estabilidad = evaluar_estabilidad(motores, ctrl)
%EVALUAR_ESTABILIDAD Polos del modelo aumentado discreto con control MIMO.
% Estado aumentado: [x_motor; thetaReferencia].
Ad = motores.Ad; Bd = motores.Bd;
Cd = motores.Cd; Dd = motores.Dd;
J = ctrl.J; KD = ctrl.KD;

Aaug = [Ad, Bd; ...
        -KD*J*Cd, eye(2)-KD*J*Dd];
Baug = [zeros(size(Ad,1),2); KD*J];
polos = eig(Aaug);
rho = max(abs(polos));

estabilidad.Aaug = Aaug;
estabilidad.Baug = Baug;
estabilidad.poles = polos;
estabilidad.spectralRadius = rho;
estabilidad.stable = all(abs(polos) < 1);

end
