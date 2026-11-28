function R = simular_sin_controlador(motores, p, cal, escenario)
%SIMULAR_SIN_CONTROLADOR Planta con comando directo, sin realimentacion optica externa.
% Convencion interna: referencia(1,:)=PAN, referencia(2,:)=TILT; columnas=muestras.
% La referencia de la fuente se envia directamente al modelo de posicion AX-12A.

N = numel(escenario.t);
reference = normalizarReferencia(escenario.reference, N);
x = zeros(motores.nx,1);
theta = zeros(2,N);
thetaRef = reference;
e = zeros(2,N);
adc = zeros(4,N);

for k = 1:N
    theta(:,k) = motores.Cd*x + motores.Dd*thetaRef(:,k);
    [e(:,k), adc(:,k)] = modelo_sensores( ...
        reference(:,k)-theta(:,k), p, cal);
    if k < N
        x = motores.Ad*x + motores.Bd*thetaRef(:,k);
    end
end

R.mode = 'Sin controlador optico externo';
R.t = escenario.t(:);
R.thetaSource = reference;
R.thetaReference = thetaRef;
R.theta = theta;
R.errorAngular = R.thetaSource-theta;
R.sensorError = e;
R.adc = adc;
R.controlIncrement = zeros(2,N);
end

function reference = normalizarReferencia(reference, N)
% Acepta 2xN (convencion vigente) y Nx2 (versiones anteriores de escenarios).
if size(reference,1) == 2 && size(reference,2) == N
    return;
elseif size(reference,1) == N && size(reference,2) == 2
    reference = reference.';
else
    error(['La referencia del escenario debe ser 2xN o Nx2. ', ...
           'Se recibio una matriz %dx%d para N=%d muestras.'], ...
           size(reference,1), size(reference,2), N);
end
end
