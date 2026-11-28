function escenario = prueba_tilt(p)
%PRUEBA_TILT Escalon de 5 grados en TILT y 0 grados en PAN.
t = (0:p.Tm:p.stepHorizon).';
refDeg = zeros(numel(t),2);
refDeg(t >= p.stepTime,2) = 5;
escenario = struct('id','P2_TILT','name','Prueba 2 - Escalon en TILT', ...
    't',t,'referenceDeg',refDeg.','reference',deg2rad(refDeg.'), ...
    'stepTimes',p.stepTime);
end
