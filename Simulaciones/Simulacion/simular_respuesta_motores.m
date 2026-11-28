function R = simular_respuesta_motores(motores, p)
%SIMULAR_RESPUESTA_MOTORES Respuesta independiente de ambos AX-12A a un escalon 5 deg.
t = (0:p.Tm:p.stepHorizon).';
N = numel(t);
ref = zeros(2,N);
ref(:,t >= p.stepTime) = repmat(deg2rad([5;5]),1,sum(t >= p.stepTime));
x = zeros(motores.nx,1);
theta = zeros(2,N);

for k = 1:N
    theta(:,k) = motores.Cd*x + motores.Dd*ref(:,k);
    if k < N
        x = motores.Ad*x + motores.Bd*ref(:,k);
    end
end

R.t = t;
R.reference = ref;
R.theta = theta;
R.error = ref-theta;
R.finalPoles = motores.polesDiscrete;
end
