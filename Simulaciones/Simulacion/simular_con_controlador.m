function R = simular_con_controlador(motores, p, cal, ctrl, escenario)
%SIMULAR_CON_CONTROLADOR Lazo cerrado con controlador integral MIMO discreto.
% e[k] = J*(thetaFuente[k]-theta[k])
% thetaRef[k+1] = thetaRef[k] + KD*e[k]
% x[k+1] = Ad*x[k] + Bd*thetaRef[k]
% Convencion: matrices angulares 2xN; filas PAN/TILT y columnas muestras.

N = numel(escenario.t);
reference = normalizarReferencia(escenario.reference, N);
x = zeros(motores.nx,1);
theta = zeros(2,N);
thetaRef = zeros(2,N);
e = zeros(2,N);
adc = zeros(4,N);
deltaRef = zeros(2,N);

for k = 1:N
    theta(:,k) = motores.Cd*x + motores.Dd*thetaRef(:,k);
    [e(:,k), adc(:,k)] = modelo_sensores( ...
        reference(:,k)-theta(:,k), p, cal);

    if k < N
        eControl = e(:,k);
        if ctrl.useDeadband
            eControl(abs(eControl) <= ctrl.deadband) = 0;
        end

        deltaRef(:,k) = ctrl.KD*eControl;
        nextReference = thetaRef(:,k) + deltaRef(:,k);

        if ctrl.quantizeReference
            nextReference = round(nextReference/ctrl.referenceResolution)*ctrl.referenceResolution;
        end
        if ctrl.useReferenceLimits
            nextReference = min(max(nextReference, ctrl.referenceMin), ctrl.referenceMax);
        end
        if p.actuator.useMechanicalLimits
            minLimit = deg2rad(p.actuator.minDeg(:));
            maxLimit = deg2rad(p.actuator.maxDeg(:));
            nextReference = min(max(nextReference,minLimit),maxLimit);
        end

        thetaRef(:,k+1) = nextReference;
        x = motores.Ad*x + motores.Bd*thetaRef(:,k);
    end
end

R.mode = 'Con controlador MIMO regularizado';
R.t = escenario.t(:);
R.thetaSource = reference;
R.thetaReference = thetaRef;
R.theta = theta;
R.errorAngular = R.thetaSource-theta;
R.sensorError = e;
R.adc = adc;
R.controlIncrement = deltaRef;
R.stability = evaluar_estabilidad(motores, ctrl);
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
