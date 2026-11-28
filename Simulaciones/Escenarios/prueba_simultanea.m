function escenario = prueba_simultanea(p)
%PRUEBA_SIMULTANEA Escalones simultaneos: PAN=5 grados, TILT=3 grados.
t = (0:p.Tm:p.stepHorizon).';
refDeg = zeros(numel(t),2);
refDeg(t >= p.stepTime,1) = 5;
refDeg(t >= p.stepTime,2) = 3;
escenario = struct('id','P3_SIMULTANEA','name','Prueba 3 - Escalon simultaneo', ...
    't',t,'referenceDeg',refDeg.','reference',deg2rad(refDeg.'), ...
    'stepTimes',p.stepTime);
end
