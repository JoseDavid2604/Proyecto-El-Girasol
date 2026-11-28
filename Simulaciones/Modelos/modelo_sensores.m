function [e, adc, U, info] = modelo_sensores(deltaTheta, p, cal)
%MODELO_SENSORES Modelo de pequena senal y reconstruccion idealizada de ADC.
% deltaTheta = [theta_fuente_PAN-theta_cabezal_PAN;
%               theta_fuente_TILT-theta_cabezal_TILT] [rad].
% La matriz J es el modelo local identificado; las cuatro salidas ADC que
% se reconstruyen aqui no son una medicion directa adicional, sino una
% representacion idealizada con suma optica constante alrededor del centro.

deltaTheta = deltaTheta(:);
if numel(deltaTheta) ~= 2
    error('deltaTheta debe contener dos componentes: PAN y TILT.');
end

if isfield(cal,'JSimulation')
    J = cal.JSimulation;
else
    J = cal.JDesign;
end
Dtarget = J*deltaTheta + cal.centerError(:);
exRaw = Dtarget(1);
eyRaw = Dtarget(2);

% Reconstruccion compatible con las definiciones diferenciales del informe.
Sc = cal.centerLevel;
U = Sc*[1+exRaw+eyRaw; ...
        1-exRaw+eyRaw; ...
        1+exRaw-eyRaw; ...
        1-exRaw-eyRaw];
U = max(U, 0); % Intensidad compensada no negativa.

adc = cal.offset(:) + U./cal.gain(:);
if p.sensor.addNoise
    adc = adc + (p.sensor.noiseScale*cal.sigmaADC(:)).*randn(4,1);
end
if p.sensor.quantizeADC
    adc = round(adc);
end
adc = min(max(adc, p.sensor.adcMin), p.sensor.adcMax);

% Recalcular los errores como lo haria el procesamiento de las cuatro LDR.
Umeasured = cal.gain(:).*(adc-cal.offset(:));
T = sum(Umeasured);
if T <= eps
    e = [0;0];
else
    Dx = (Umeasured(1)+Umeasured(3)-Umeasured(2)-Umeasured(4))/T;
    Dy = (Umeasured(1)+Umeasured(2)-Umeasured(3)-Umeasured(4))/T;
    e = [Dx;Dy]-cal.centerError(:);
end

info.deltaTheta = deltaTheta;
info.totalCompensatedSignal = T;
info.Umeasured = Umeasured;
info.eIdeal = J*deltaTheta;
info.linearModelValidRangeDeg = p.sensor.localRangeDeg;

end
