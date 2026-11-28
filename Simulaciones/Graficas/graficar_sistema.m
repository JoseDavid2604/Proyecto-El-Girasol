function graficar_sistema(p, escenario, Rpre, Rpost, metricas)
%GRAFICAR_SISTEMA Genera figuras de seguimiento y comparacion pre/post MIMO.
figDir = fullfile(p.outputDir,'Figuras');
if p.saveFigures && exist(figDir,'dir') ~= 7, mkdir(figDir); end
if p.showFigures, vis='on'; else, vis='off'; end
id = escenario.id;

% 1. Referencias y posiciones reales.
f1 = figure('Name',[escenario.name ' - posiciones'],'Color','w','Visible',vis);
subplot(2,1,1); hold on;
plot(escenario.t,rad2deg(escenario.reference(1,:)),'k--','LineWidth',1.5);
plot(Rpre.t,rad2deg(Rpre.theta(1,:)),':','LineWidth',1.5);
plot(Rpost.t,rad2deg(Rpost.theta(1,:)),'LineWidth',1.7);
grid on; xlabel('Tiempo [s]'); ylabel('PAN [deg]'); title('Seguimiento del eje PAN');
legend('Fuente / referencia','Sin controlador optico externo','Con MIMO regularizado','Location','best');
subplot(2,1,2); hold on;
plot(escenario.t,rad2deg(escenario.reference(2,:)),'k--','LineWidth',1.5);
plot(Rpre.t,rad2deg(Rpre.theta(2,:)),':','LineWidth',1.5);
plot(Rpost.t,rad2deg(Rpost.theta(2,:)),'LineWidth',1.7);
grid on; xlabel('Tiempo [s]'); ylabel('TILT [deg]'); title('Seguimiento del eje TILT');
legend('Fuente / referencia','Sin controlador optico externo','Con MIMO regularizado','Location','best');
saveIfRequested(f1,fullfile(figDir,[id '_01_seguimiento.png']),p);

% 2. Error angular respecto a la fuente.
f2 = figure('Name',[escenario.name ' - error angular'],'Color','w','Visible',vis);
subplot(2,1,1); hold on;
plot(Rpre.t,rad2deg(Rpre.errorAngular(1,:)),':','LineWidth',1.5);
plot(Rpost.t,rad2deg(Rpost.errorAngular(1,:)),'LineWidth',1.7);
grid on; xlabel('Tiempo [s]'); ylabel('Error PAN [deg]'); title('Error angular PAN');
legend('Sin controlador externo','Con MIMO regularizado','Location','best');
subplot(2,1,2); hold on;
plot(Rpre.t,rad2deg(Rpre.errorAngular(2,:)),':','LineWidth',1.5);
plot(Rpost.t,rad2deg(Rpost.errorAngular(2,:)),'LineWidth',1.7);
grid on; xlabel('Tiempo [s]'); ylabel('Error TILT [deg]'); title('Error angular TILT');
legend('Sin controlador externo','Con MIMO regularizado','Location','best');
saveIfRequested(f2,fullfile(figDir,[id '_02_error_angular.png']),p);

% 3. Errores normalizados entregados por los sensores.
f3 = figure('Name',[escenario.name ' - errores sensores'],'Color','w','Visible',vis);
subplot(2,1,1); hold on;
plot(Rpre.t,Rpre.sensorError(1,:),':','LineWidth',1.5);
plot(Rpost.t,Rpost.sensorError(1,:),'LineWidth',1.7);
grid on; xlabel('Tiempo [s]'); ylabel('e_x'); title('Error normalizado horizontal');
legend('Sin controlador externo','Con MIMO regularizado','Location','best');
subplot(2,1,2); hold on;
plot(Rpre.t,Rpre.sensorError(2,:),':','LineWidth',1.5);
plot(Rpost.t,Rpost.sensorError(2,:),'LineWidth',1.7);
grid on; xlabel('Tiempo [s]'); ylabel('e_y'); title('Error normalizado vertical');
legend('Sin controlador externo','Con MIMO regularizado','Location','best');
saveIfRequested(f3,fullfile(figDir,[id '_03_errores_sensores.png']),p);

% 4. ADC reconstruidos por el modelo local; rotular como simulados.
f4 = figure('Name',[escenario.name ' - ADC'],'Color','w','Visible',vis);
plot(Rpost.t,Rpost.adc.','LineWidth',1.2);
grid on; xlabel('Tiempo [s]'); ylabel('ADC reconstruido');
title('Cuatro canales LDR - reconstruccion idealizada desde el Jacobiano');
legend('S1','S2','S3','S4','Location','best');
saveIfRequested(f4,fullfile(figDir,[id '_04_ADC_reconstruidos.png']),p);

% 5. Referencias enviadas a motores e incrementos del controlador.
f5 = figure('Name',[escenario.name ' - acciones de control'],'Color','w','Visible',vis);
subplot(2,1,1); hold on;
plot(Rpost.t,rad2deg(Rpost.thetaReference(1,:)),'LineWidth',1.5);
plot(Rpost.t,rad2deg(Rpost.thetaReference(2,:)),'LineWidth',1.5);
grid on; xlabel('Tiempo [s]'); ylabel('Referencia motor [deg]');
title('Referencias internas enviadas a PAN y TILT');
legend('Referencia motor PAN','Referencia motor TILT','Location','best');
subplot(2,1,2); hold on;
plot(Rpost.t,rad2deg(Rpost.controlIncrement(1,:)),'LineWidth',1.3);
plot(Rpost.t,rad2deg(Rpost.controlIncrement(2,:)),'LineWidth',1.3);
grid on; xlabel('Tiempo [s]'); ylabel('Incremento [deg/muestra]');
title('Incrementos calculados por el controlador MIMO');
legend('Incremento PAN','Incremento TILT','Location','best');
saveIfRequested(f5,fullfile(figDir,[id '_05_accion_control.png']),p);

% Resumen numerico compacto en consola.
fprintf('\n%s\n', escenario.name);
disp(metricas);

end

function saveIfRequested(fig, filename, p)
if p.saveFigures, saveas(fig,filename); end
if p.closeFiguresAfterSaving, close(fig); end
end
