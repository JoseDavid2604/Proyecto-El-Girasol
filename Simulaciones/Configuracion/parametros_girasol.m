function p = parametros_girasol(projectRoot)
%PARAMETROS_GIRASOL Parametros centrales de las simulaciones de El Girasol.
% Angulos internos en radianes; las graficas y tablas se convierten a grados.

if nargin < 1 || isempty(projectRoot)
    thisFile = mfilename('fullpath');
    thisDir = fileparts(thisFile);
    projectRoot = fileparts(fileparts(thisDir));
end

p.projectRoot = projectRoot;
p.simulationRoot = fileparts(fileparts(mfilename('fullpath')));
p.Tm = 0.020;                         % Periodo de muestreo [s]
p.stepTime = 0.50;                    % Instante de escalon [s]
p.stepHorizon = 3.00;                 % Horizonte pruebas 1 a 3 [s]
p.sequenceHorizon = 12.00;            % Horizonte prueba 4 [s]
p.randomSeed = 7;

% Modelos experimentales AX-12A del informe (salida: posicion angular).
p.motor.PAN.num = 632.5;
p.motor.PAN.den = [1 25.33 641.1];
p.motor.TILT.num = 627.3;
p.motor.TILT.den = [1 25.10 633.8];
p.motor.positionResolutionDeg = 300/1023; % Resolucion nominal AX-12A [deg/cuenta]

% Jacobiano de pequena senal usado para disenar el controlador del informe.
% Filas: [e_x; e_y]. Columnas: [deltaPAN; deltaTILT]. Unidades: 1/rad.
p.sensor.JReport = [-0.06485802, -0.02230000; ...
                    -0.06270000, -0.01687204];
p.sensor.offsetReport = [4.18; 33.03; 94.38; 127.30];
p.sensor.gainReport = [0.879711; 0.891191; 1.081451; 1.224761];
p.sensor.centerLevelReport = 815.36;  % Promedio compensado por canal [ADC]
p.sensor.localRangeDeg = 10;
p.sensor.samplesToAverage = 10;
p.sensor.adcMin = 0;
p.sensor.adcMax = 1023;
p.sensor.addNoise = false;            % Nominal: sin ruido agregado
p.sensor.quantizeADC = false;         % Nominal: sin cuantizacion ADC
p.sensor.noiseScale = 1.0;            % Multiplicador de sigma estimada de los CSV

% Controlador integral MIMO regularizado reportado.
p.controller.lambda = 0.0026473953;
p.controller.KR = [191.2124, -295.2918; ...
                   -782.4616, 797.9920]; % Ganancia continua [1/s] en conv. del informe
p.controller.KD = p.Tm*p.controller.KR; % Ganancia incremental discreta [rad/error]
p.controller.useDeadband = false;
p.controller.deadband = [0; 0];        % Se deja en cero hasta validar umbrales
p.controller.useReferenceLimits = false;
p.controller.referenceMinDeg = [-Inf; -Inf];
p.controller.referenceMaxDeg = [ Inf;  Inf];
p.controller.quantizeReference = false;
p.controller.useMeasuredJacobian = false; % El KD publicado fue disenado con JReport

% Los limites mecanicos del cabezal montado no estan documentados en el informe.
% Por eso no se inventan: los limites quedan desactivados y configurables.
p.actuator.useMechanicalLimits = false;
p.actuator.minDeg = [-Inf; -Inf];
p.actuator.maxDeg = [ Inf;  Inf];

% Archivos experimentales existentes en el repositorio.
p.files.darkAmbient = fullfile(projectRoot, 'Fotoresistencias', 'oscuridad_ambiente.csv');
p.files.center = fullfile(projectRoot, 'Fotoresistencias', 'centro.csv');
p.files.angles = fullfile(projectRoot, 'Fotoresistencias', 'angulos.csv');

% Salida de resultados.
p.outputDir = fullfile(p.simulationRoot, 'Resultados');
p.saveFigures = true;
p.saveMAT = true;
p.saveCSV = true;
p.showFigures = true;
p.closeFiguresAfterSaving = false;

% Escenarios segun el alcance acordado.
p.scenario.sequenceTimes = [0 2 4 6 8 10];
p.scenario.sequenceAnglesDeg = [ ...
     0   0;
     5   0;
     5   3;
    -5   3;
    -5  -3;
     0   0];

end
