function sweep = simular_caracterizacion_sensores(p, cal)
%SIMULAR_CARACTERIZACION_SENSORES Barre PAN y TILT en el rango local +/-10 grados.
angles = linspace(-p.sensor.localRangeDeg, p.sensor.localRangeDeg, 201);
N = numel(angles);
sweep.angleDeg = angles;
sweep.panADC = zeros(N,4);
sweep.tiltADC = zeros(N,4);
sweep.panError = zeros(N,2);
sweep.tiltError = zeros(N,2);

for k = 1:N
    [ePan, adcPan] = modelo_sensores([deg2rad(angles(k));0], p, cal);
    [eTilt, adcTilt] = modelo_sensores([0;deg2rad(angles(k))], p, cal);
    sweep.panError(k,:) = ePan(:).';
    sweep.tiltError(k,:) = eTilt(:).';
    sweep.panADC(k,:) = adcPan(:).';
    sweep.tiltADC(k,:) = adcTilt(:).';
end

sweep.description = ['ADC reconstruidos desde el Jacobiano local y nivel ', ...
    'total constante; no son datos ADC experimentales.'];

end
