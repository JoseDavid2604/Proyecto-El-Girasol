function resultados = main_simulaciones(varargin)
%MAIN_SIMULACIONES Programa principal de simulaciones de El Girasol.
%
% Uso:
%   resultados = main_simulaciones;
%   resultados = main_simulaciones('ShowFigures',false);
%   resultados = main_simulaciones('ShowFigures',false,'SaveResults',true, ...
%                                  'AddNoise',true,'QuantizeADC',true);
%
% Requiere MATLAB base; no requiere Control System Toolbox.
% Coloque esta carpeta Simulaciones dentro del repositorio Proyecto-El-Girasol
% para que pueda leer los tres CSV originales de Fotoresistencias.

parser = inputParser;
addParameter(parser,'ShowFigures',true,@(x)islogical(x)||isnumeric(x));
addParameter(parser,'SaveResults',true,@(x)islogical(x)||isnumeric(x));
addParameter(parser,'AddNoise',false,@(x)islogical(x)||isnumeric(x));
addParameter(parser,'QuantizeADC',false,@(x)islogical(x)||isnumeric(x));
addParameter(parser,'UseMeasuredJacobian',false,@(x)islogical(x)||isnumeric(x));
parse(parser,varargin{:});
opts = parser.Results;

simulationRoot = fileparts(mfilename('fullpath'));
projectRoot = fileparts(simulationRoot);
addpath(genpath(simulationRoot));

p = parametros_girasol(projectRoot);
p.showFigures = logical(opts.ShowFigures);
p.saveMAT = logical(opts.SaveResults);
p.saveCSV = logical(opts.SaveResults);
p.saveFigures = logical(opts.SaveResults);
p.sensor.addNoise = logical(opts.AddNoise);
p.sensor.quantizeADC = logical(opts.QuantizeADC);
p.controller.useMeasuredJacobian = logical(opts.UseMeasuredJacobian);

if exist(p.outputDir,'dir') ~= 7
    mkdir(p.outputDir);
end
rng(p.randomSeed,'twister');

fprintf('\n============================================================\n');
fprintf(' SIMULACIONES MODULARES - SISTEMA EL GIRASOL\n');
fprintf('============================================================\n');
fprintf('Periodo de muestreo: %.3f s\n',p.Tm);
fprintf('Unidades internas: radianes\n');
fprintf('Controlador: integral MIMO regularizado\n');

%% 1. Cargar calibracion y construir modelos
cal = cargar_calibracion(p);
motores = modelo_motores(p);
ctrl = controlador_mimo(p,cal);
cal.JSimulation = ctrl.J;
estabilidad = evaluar_estabilidad(motores,ctrl);

fprintf('\n--- Calibracion de sensores ---\n');
fprintf('Fuente: %s\n',cal.calibrationSource);
fprintf('Offsets [ADC]: '); fprintf('%.3f ',cal.offset); fprintf('\n');
fprintf('Ganancias: '); fprintf('%.6f ',cal.gain); fprintf('\n');
fprintf('Nivel compensado central: %.3f ADC\n',cal.centerLevel);
fprintf('Jacobiano del controlador [1/rad]:\n'); disp(ctrl.J);
if cal.hasExperimentalData
    fprintf('Jacobiano recalculado desde CSV [1/rad]:\n'); disp(cal.JMeasured);
    fprintf('Sigma ADC estimada en centro: '); fprintf('%.3f ',cal.sigmaADC); fprintf('\n');
elseif p.sensor.addNoise
    warning('Se activo AddNoise, pero sin CSV no hay sigma experimental. El ruido sera cero.');
end

fprintf('\n--- Estabilidad del lazo MIMO discreto nominal ---\n');
fprintf('Radio espectral: %.6f\n',estabilidad.spectralRadius);
if estabilidad.stable
    fprintf('Resultado: ESTABLE (todos los polos dentro del circulo unitario).\n');
else
    fprintf('Resultado: INESTABLE (al menos un polo fuera o sobre el circulo unitario).\n');
end
fprintf('Polos del modelo aumentado:\n'); disp(estabilidad.poles);

%% 2. Simulaciones individuales de sensores y motores
sensorSweep = simular_caracterizacion_sensores(p,cal);
graficar_sensores(p,cal,sensorSweep);
motorResponse = simular_respuesta_motores(motores,p);
graficar_motores(p,motorResponse);

%% 3. Cuatro escenarios de sistema completo, antes y despues del controlador
escenarios = crear_escenarios(p);
numScenarios = numel(escenarios);
testResults = repmat(struct('scenario',[],'pre',[],'post',[], ...
    'metricsPre',[],'metricsPost',[],'metrics',[]),numScenarios,1);
metricsAll = [];

for k = 1:numScenarios
    escenario = escenarios(k);
    fprintf('\n============================================================\n');
    fprintf('%s\n',escenario.name);
    fprintf('============================================================\n');

    % Se reinicia la semilla antes de cada condicion para aplicar la misma
    % secuencia de ruido aleatorio en pre y post, si se activa AddNoise.
    rng(p.randomSeed+k,'twister');
    Rpre = simular_sin_controlador(motores,p,cal,escenario);
    rng(p.randomSeed+k,'twister');
    Rpost = simular_con_controlador(motores,p,cal,ctrl,escenario);

    Mpre = calcular_metricas(Rpre,escenario);
    Mpost = calcular_metricas(Rpost,escenario);
    M = comparar_resultados(Mpre,Mpost);

    testResults(k).scenario = escenario;
    testResults(k).pre = Rpre;
    testResults(k).post = Rpost;
    testResults(k).metricsPre = Mpre;
    testResults(k).metricsPost = Mpost;
    testResults(k).metrics = M;

    if isempty(metricsAll)
        metricsAll = M;
    else
        metricsAll = [metricsAll; M]; %#ok<AGROW>
    end

    graficar_sistema(p,escenario,Rpre,Rpost,M);
end

%% 4. Consolidar y guardar resultados
resultados.date = datestr(now,'yyyy-mm-dd HH:MM:SS');
resultados.parameters = p;
resultados.calibration = cal;
resultados.motors = motores;
resultados.controller = ctrl;
resultados.closedLoopStability = estabilidad;
resultados.sensorSweep = sensorSweep;
resultados.motorResponse = motorResponse;
resultados.tests = testResults;
resultados.metrics = metricsAll;

fprintf('\n============================================================\n');
fprintf(' TABLA CONSOLIDADA DE METRICAS\n');
fprintf('============================================================\n');
disp(metricsAll);

if p.saveCSV
    csvFile = fullfile(p.outputDir,'metricas_comparativas.csv');
    writetable(metricsAll,csvFile);
    fprintf('Tabla guardada en: %s\n',csvFile);
end
if p.saveMAT
    matFile = fullfile(p.outputDir,'resultados_simulaciones.mat');
    save(matFile,'resultados','-v7.3');
    fprintf('Resultados MAT guardados en: %s\n',matFile);
end

fprintf('\nSimulaciones terminadas. Figuras y resultados: %s\n',p.outputDir);

end
