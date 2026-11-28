function M = calcular_metricas(R, escenario)
%CALCULAR_METRICAS Metricas por eje y por transicion del sistema completo.
% Un evento se define como un cambio de referencia en cualquiera de los ejes.
% Si un eje no cambia en ese evento, se cuantifica como perturbacion cruzada.

axisNames = {'PAN','TILT'};
reference = R.thetaSource;
events = find(any(abs(diff(reference,1,2)) > 1e-10,1)) + 1;
rows = cell(2,11);
crossTolerance = deg2rad(0.5); % Criterio de recuperacion para eje no comandado

for ax = 1:2
    t = R.t(:);
    ref = reference(ax,:).';
    y = R.theta(ax,:).';
    errorDeg = rad2deg(ref-y);
    settleEach = nan(numel(events),1);
    overshootEach = nan(numel(events),1);
    crossExcursionEach = nan(numel(events),1);

    for q = 1:numel(events)
        idx0 = events(q);
        if q < numel(events)
            idx1 = events(q+1)-1;
        else
            idx1 = numel(t);
        end
        if idx1 < idx0, continue; end

        target = ref(idx0);
        previous = ref(idx0-1);
        delta = target-previous;
        segment = y(idx0:idx1);

        if abs(delta) > 1e-10
            tolerance = max(0.02*abs(delta), deg2rad(0.02));
            directionalPeak = max(sign(delta)*(segment-target));
            overshootEach(q) = max(0,100*directionalPeak/max(abs(delta),eps));
        else
            % En un evento del otro eje, se mide la excursion cruzada y
            % el tiempo requerido para volver al valor de referencia.
            tolerance = crossTolerance;
            crossExcursionEach(q) = rad2deg(max(abs(segment-target)));
        end

        outside = find(abs(segment-target) > tolerance,1,'last');
        if isempty(outside)
            settleEach(q) = 0;
        elseif outside < numel(segment)
            settleEach(q) = t(idx0+outside)-t(idx0);
        else
            settleEach(q) = NaN;
        end
    end

    if isempty(events)
        worstSettling = NaN;
        worstOvershoot = NaN;
        maxCrossExcursion = 0;
        allSettled = true;
    else
        allSettled = all(isfinite(settleEach));
        if allSettled
            worstSettling = max(settleEach);
        else
            worstSettling = NaN;
        end
        validOvershoot = overshootEach(isfinite(overshootEach));
        if isempty(validOvershoot)
            worstOvershoot = NaN;
        else
            worstOvershoot = max(validOvershoot);
        end
        validCross = crossExcursionEach(isfinite(crossExcursionEach));
        if isempty(validCross)
            maxCrossExcursion = 0;
        else
            maxCrossExcursion = max(validCross);
        end
    end

    rmsError = sqrt(mean(errorDeg.^2));
    peakError = max(abs(errorDeg));
    finalError = errorDeg(end);
    peakAngle = max(abs(rad2deg(y)));

    rows(ax,:) = {escenario.name, R.mode, axisNames{ax}, ...
        rmsError, peakError, finalError, worstSettling, ...
        worstOvershoot, maxCrossExcursion, peakAngle, allSettled};
end

M = cell2table(rows, 'VariableNames', { ...
    'Scenario','Mode','Axis','RMS_Error_deg','Peak_Error_deg', ...
    'Final_Error_deg','WorstSettlingTime_s','WorstOvershoot_pct', ...
    'MaxCrossDisturbance_deg','PeakAbsolutePosition_deg', ...
    'AllTransitionsSettled'});

end
