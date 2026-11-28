function escenario = prueba_pan(p)
%PRUEBA_PAN Escalon de 5 grados en PAN y 0 grados en TILT.
t = (0:p.Tm:p.stepHorizon).';
refDeg = zeros(numel(t),2);
refDeg(t >= p.stepTime,1) = 5;
escenario = struct('id','P1_PAN','name','Prueba 1 - Escalon en PAN', ...
    't',t,'referenceDeg',refDeg.','reference',deg2rad(refDeg.'), ...
    'stepTimes',p.stepTime);
end
