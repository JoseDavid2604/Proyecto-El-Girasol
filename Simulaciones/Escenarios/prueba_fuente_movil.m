function escenario = prueba_fuente_movil(p)
%PRUEBA_FUENTE_MOVIL Secuencia de referencias angulares en PAN y TILT.
% Secuencia inicial propuesta en el plan; se puede editar en parametros_girasol.
t = (0:p.Tm:p.sequenceHorizon).';
changeTimes = p.scenario.sequenceTimes(:);
anglesDeg = p.scenario.sequenceAnglesDeg;
refDeg = zeros(numel(t),2);
for k = 1:numel(changeTimes)
    idx = t >= changeTimes(k);
    refDeg(idx,:) = repmat(anglesDeg(k,:), sum(idx), 1);
end
escalonIdx = find(any(abs(diff(refDeg,1,1)) > 1e-12,2))+1;
escenario = struct('id','P4_FUENTE_MOVIL','name','Prueba 4 - Cambios de posicion de la fuente', ...
    't',t,'referenceDeg',refDeg.','reference',deg2rad(refDeg.'), ...
    'stepTimes',t(escalonIdx));
end
