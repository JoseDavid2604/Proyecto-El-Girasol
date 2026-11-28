function cal = cargar_calibracion(p)
%CARGAR_CALIBRACION Carga CSV LDR y obtiene calibracion reproducible.
% Si los CSV no estan disponibles, usa los valores identificados del informe.
% El Jacobiano usado en el lazo de control permanece en JReport por defecto;
% JMeasured se calcula para comparacion, pero no sustituye silenciosamente JReport.

cal.offset = p.sensor.offsetReport(:);
cal.gain = p.sensor.gainReport(:);
cal.centerLevel = p.sensor.centerLevelReport;
cal.centerError = [0; 0];
cal.JDesign = p.sensor.JReport;
cal.JMeasured = nan(2,2);
cal.sigmaADC = zeros(4,1);
cal.hasExperimentalData = false;
cal.calibrationSource = 'Valores identificados reportados en el informe';
cal.experimental = struct();

filesAvailable = exist(p.files.darkAmbient, 'file') == 2 && ...
                 exist(p.files.center, 'file') == 2 && ...
                 exist(p.files.angles, 'file') == 2;
if ~filesAvailable
    warning(['No se encontraron los tres CSV de Fotoresistencias. ', ...
        'Se usaran los parametros publicados en el informe. ', ...
        'Coloque el directorio Simulaciones dentro del repositorio para cargar los CSV.']);
    return;
end

try
    Tdark = readTableFlexible(p.files.darkAmbient);
    Tcenter = readTableFlexible(p.files.center);
    Tangles = readTableFlexible(p.files.angles);

    % Resumir las cuatro repeticiones independientes del archivo centro.csv.
    centerIteration = getNumericColumn(Tcenter, 'Iteracion');
    centerN = getNumericColumn(Tcenter, 'N');
    centerSignals = getSignalMatrix(Tcenter);
    iterationIDs = unique(centerIteration, 'stable');
    centerRepeatMean = nan(numel(iterationIDs),4);
    centerRepeatStd = nan(numel(iterationIDs),4);
    for r = 1:numel(iterationIDs)
        ridx = find(centerIteration == iterationIDs(r));
        [~,rorder] = sort(centerN(ridx));
        ridx = ridx(rorder);
        ridx = takeLast(ridx, p.sensor.samplesToAverage);
        centerRepeatMean(r,:) = mean(centerSignals(ridx,:),1);
        centerRepeatStd(r,:) = std(centerSignals(ridx,:),0,1);
    end

    darkCond = upper(strtrim(getTextColumn(Tdark, 'Condicion')));
    darkN = getNumericColumn(Tdark, 'N');
    darkSignals = getSignalMatrix(Tdark);
    darkIdx = find(darkCond == "OSCURIDAD");
    if isempty(darkIdx)
        error('oscuridad_ambiente.csv no contiene la condicion OSCURIDAD.');
    end
    [~, order] = sort(darkN(darkIdx));
    darkIdx = darkIdx(order);
    darkIdx = takeLast(darkIdx, p.sensor.samplesToAverage);
    offset = mean(darkSignals(darkIdx,:), 1).';

    cond = upper(strtrim(getTextColumn(Tangles, 'Condicion')));
    angleDeg = getNumericColumn(Tangles, 'Angulo_deg');
    axisName = upper(strtrim(getTextColumn(Tangles, 'Eje')));
    sampleN = getNumericColumn(Tangles, 'N');
    signals = getSignalMatrix(Tangles);

    uniqueConditions = unique(cond, 'stable');
    nCond = numel(uniqueConditions);
    meanADC = nan(nCond,4);
    stdADC = nan(nCond,4);
    angleByCondition = nan(nCond,1);
    axisByCondition = strings(nCond,1);

    for k = 1:nCond
        idx = find(cond == uniqueConditions(k));
        [~, order] = sort(sampleN(idx));
        idx = idx(order);
        idx = takeLast(idx, p.sensor.samplesToAverage);
        meanADC(k,:) = mean(signals(idx,:), 1);
        stdADC(k,:) = std(signals(idx,:), 0, 1);
        valuesAngle = unique(angleDeg(cond == uniqueConditions(k)));
        valuesAxis = unique(axisName(cond == uniqueConditions(k)));
        if numel(valuesAngle) ~= 1 || numel(valuesAxis) ~= 1
            error('La condicion %s no tiene un angulo/eje unico.', uniqueConditions(k));
        end
        angleByCondition(k) = valuesAngle(1);
        axisByCondition(k) = valuesAxis(1);
    end

    centerMask = uniqueConditions == "CENTRO_0" & ...
                 angleByCondition == 0 & axisByCondition == "CENTRO";
    if nnz(centerMask) ~= 1
        error('angulos.csv debe contener una unica condicion CENTRO_0,0,CENTRO.');
    end
    centerRaw = meanADC(centerMask,:).';
    centerCorrected = centerRaw - offset;
    if any(centerCorrected <= 0)
        error('Las lecturas corregidas del centro deben ser positivas.');
    end

    centerLevel = mean(centerCorrected);
    gain = centerLevel ./ centerCorrected;

    % Calcular errores normalizados experimentales por condicion.
    corrected = (meanADC - offset.').*gain.';
    total = sum(corrected,2);
    Dx = nan(nCond,1);
    Dy = nan(nCond,1);
    for k = 1:nCond
        if total(k) > eps && all(corrected(k,:) >= 0)
            Dx(k) = (corrected(k,1)+corrected(k,3)- ...
                     corrected(k,2)-corrected(k,4))/total(k);
            Dy(k) = (corrected(k,1)+corrected(k,2)- ...
                     corrected(k,3)-corrected(k,4))/total(k);
        end
    end

    correctedCenter = centerCorrected.*gain;
    totalCenter = sum(correctedCenter);
    Dx0 = (correctedCenter(1)+correctedCenter(3)- ...
           correctedCenter(2)-correctedCenter(4))/totalCenter;
    Dy0 = (correctedCenter(1)+correctedCenter(2)- ...
           correctedCenter(3)-correctedCenter(4))/totalCenter;
    ex = Dx-Dx0;
    ey = Dy-Dy0;

    panIdx = axisByCondition == "PAN" & abs(angleByCondition) <= p.sensor.localRangeDeg;
    tiltIdx = axisByCondition == "TILT" & abs(angleByCondition) <= p.sensor.localRangeDeg;
    if nnz(panIdx) < 2 || nnz(tiltIdx) < 2
        error('No hay suficientes posiciones experimentales dentro de +/-10 grados.');
    end

    % Ajustes lineales restringidos al origen; errores por grado.
    j11 = fitOrigin(angleByCondition(panIdx), ex(panIdx));
    j21 = fitOrigin(angleByCondition(panIdx), ey(panIdx));
    j12 = fitOrigin(angleByCondition(tiltIdx), ex(tiltIdx));
    j22 = fitOrigin(angleByCondition(tiltIdx), ey(tiltIdx));
    Jdeg = [j11 j12; j21 j22];
    Jrad = Jdeg*(180/pi);

    % Estimacion descriptiva del ruido usando la dispersion de las muestras
    % finales de la condicion central, obtenida del conjunto de angulos.csv.
    centerRows = find(cond == "CENTRO_0");
    [~, order] = sort(sampleN(centerRows));
    centerRows = centerRows(order);
    centerRows = takeLast(centerRows, p.sensor.samplesToAverage);
    sigmaADC = std(signals(centerRows,:), 0, 1).';

    cal.offset = offset;
    cal.gain = gain;
    cal.centerLevel = centerLevel;
    cal.centerError = [Dx0; Dy0];
    cal.JMeasured = Jrad;
    cal.sigmaADC = sigmaADC;
    cal.hasExperimentalData = true;
    cal.calibrationSource = 'CSV experimentales: oscuridad_ambiente.csv, centro.csv y angulos.csv';

    % Datos para graficar las mediciones experimentales.
    cal.experimental.centerRepeatIterations = iterationIDs;
    cal.experimental.centerRepeatMean = centerRepeatMean;
    cal.experimental.centerRepeatStd = centerRepeatStd;
    cal.experimental.conditions = uniqueConditions;
    cal.experimental.angleDeg = angleByCondition;
    cal.experimental.axis = axisByCondition;
    cal.experimental.meanADC = meanADC;
    cal.experimental.stdADC = stdADC;
    cal.experimental.ex = ex;
    cal.experimental.ey = ey;
    cal.experimental.panMask = axisByCondition == "PAN";
    cal.experimental.tiltMask = axisByCondition == "TILT";

catch ME
    warning('No se pudo procesar la calibracion CSV (%s). Se usan parametros del informe.', ME.message);
    cal.offset = p.sensor.offsetReport(:);
    cal.gain = p.sensor.gainReport(:);
    cal.centerLevel = p.sensor.centerLevelReport;
    cal.centerError = [0;0];
    cal.JDesign = p.sensor.JReport;
    cal.JMeasured = nan(2,2);
    cal.sigmaADC = zeros(4,1);
    cal.hasExperimentalData = false;
    cal.calibrationSource = 'Valores del informe (fallback por fallo de lectura CSV)';
    cal.experimental = struct();
end

% El controlador existente fue disenado con el Jacobiano del informe.
cal.JDesign = p.sensor.JReport;

end

function T = readTableFlexible(filename)
% Los archivos del repositorio tienen extension CSV pero usan tabuladores.
try
    T = readtable(filename, 'FileType', 'text', 'Delimiter', sprintf('\t'));
    if width(T) <= 1
        T = readtable(filename, 'FileType', 'text', 'Delimiter', ',');
    end
catch
    T = readtable(filename);
end
end

function values = getNumericColumn(T, name)
idx = find(strcmpi(T.Properties.VariableNames, name), 1);
if isempty(idx), error('Falta la columna %s.', name); end
raw = T{:,idx};
if isnumeric(raw), values = double(raw(:));
else, values = str2double(string(raw(:)));
end
end

function values = getTextColumn(T, name)
idx = find(strcmpi(T.Properties.VariableNames, name), 1);
if isempty(idx), error('Falta la columna %s.', name); end
values = string(T{:,idx});
values = values(:);
end

function X = getSignalMatrix(T)
X = [getNumericColumn(T,'S1'), getNumericColumn(T,'S2'), ...
     getNumericColumn(T,'S3'), getNumericColumn(T,'S4')];
end

function idx = takeLast(idx, n)
idx = idx(max(1,numel(idx)-n+1):end);
end

function slope = fitOrigin(x, y)
x = x(:); y = y(:);
valid = isfinite(x) & isfinite(y);
x = x(valid); y = y(valid);
if numel(x) < 2 || sum(x.^2) <= eps
    error('Datos insuficientes para el ajuste lineal por el origen.');
end
slope = (x'*y)/(x'*x);
end
