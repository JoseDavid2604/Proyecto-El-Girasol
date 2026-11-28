function ctrl = controlador_mimo(p, cal)
%CONTROLADOR_MIMO Configura el controlador integral multivariable regularizado.
% La ganancia discreta se calcula como KD = Tm*KR, igual que en el informe.

if p.controller.useMeasuredJacobian
    if ~cal.hasExperimentalData || any(~isfinite(cal.JMeasured(:)))
        error('Se solicito J experimental, pero no fue posible calcularla desde los CSV.');
    end
    warning(['El controlador publicado fue disenado con JReport. ', ...
        'Usar JMeasured cambia el lazo y requiere redisenar/verificar las ganancias.']);
    ctrl.J = cal.JMeasured;
else
    ctrl.J = p.sensor.JReport;
end

ctrl.lambda = p.controller.lambda;
ctrl.KR = p.controller.KR;
ctrl.KD = p.Tm*ctrl.KR;
ctrl.sampleTime = p.Tm;
ctrl.deadband = p.controller.deadband(:);
ctrl.useDeadband = p.controller.useDeadband;
ctrl.useReferenceLimits = p.controller.useReferenceLimits;
ctrl.referenceMin = deg2rad(p.controller.referenceMinDeg(:));
ctrl.referenceMax = deg2rad(p.controller.referenceMaxDeg(:));
ctrl.quantizeReference = p.controller.quantizeReference;
ctrl.referenceResolution = deg2rad(p.motor.positionResolutionDeg);

if any(size(ctrl.J) ~= [2 2]) || any(size(ctrl.KD) ~= [2 2])
    error('La matriz de sensores y el controlador deben ser matrices 2x2.');
end

end
