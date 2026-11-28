function graficar_sensores(p, cal, sweep)
%GRAFICAR_SENSORES Grafica mediciones de sensores y modelo local.
figDir = fullfile(p.outputDir, 'Figuras');
if p.saveFigures && exist(figDir,'dir') ~= 7, mkdir(figDir); end
vis = onOff(p.showFigures);

% Figura 1: datos ADC de caracterizacion experimental, si estan disponibles.
f1 = figure('Name','Sensores - caracterizacion ADC','Color','w','Visible',vis);
if cal.hasExperimentalData
    ex = cal.experimental;
    subplot(2,1,1);
    hold on;
    idx = find(ex.panMask);
    [~,ord] = sort(ex.angleDeg(idx)); idx = idx(ord);
    for j = 1:4
        plot(ex.angleDeg(idx), ex.meanADC(idx,j), 'o-', 'LineWidth',1.2);
    end
    grid on; xlabel('Desviacion PAN [deg]'); ylabel('ADC promedio');
    title('Mediciones experimentales de LDR ante desplazamiento PAN');
    legend('S1','S2','S3','S4','Location','best');

    subplot(2,1,2);
    hold on;
    idx = find(ex.tiltMask);
    [~,ord] = sort(ex.angleDeg(idx)); idx = idx(ord);
    for j = 1:4
        plot(ex.angleDeg(idx), ex.meanADC(idx,j), 'o-', 'LineWidth',1.2);
    end
    grid on; xlabel('Desviacion TILT [deg]'); ylabel('ADC promedio');
    title('Mediciones experimentales de LDR ante desplazamiento TILT');
    legend('S1','S2','S3','S4','Location','best');
else
    subplot(2,1,1);
    plot(sweep.angleDeg, sweep.panADC, 'LineWidth',1.3); grid on;
    xlabel('Desviacion PAN [deg]'); ylabel('ADC reconstruido');
    title('Reconstruccion idealizada de cuatro canales ante PAN');
    legend('S1','S2','S3','S4','Location','best');
    subplot(2,1,2);
    plot(sweep.angleDeg, sweep.tiltADC, 'LineWidth',1.3); grid on;
    xlabel('Desviacion TILT [deg]'); ylabel('ADC reconstruido');
    title('Reconstruccion idealizada de cuatro canales ante TILT');
    legend('S1','S2','S3','S4','Location','best');
end
saveIfRequested(f1, fullfile(figDir,'01_sensores_ADC.png'), p);

% Figura 2: respuesta de los errores normalizados. Incluye puntos experimentales
% y las rectas del Jacobiano usado por el controlador.
f2 = figure('Name','Sensores - errores y Jacobiano','Color','w','Visible',vis);
angles = sweep.angleDeg(:);
if isfield(cal,'JSimulation')
    J = cal.JSimulation;
else
    J = cal.JDesign;
end
subplot(2,2,1); hold on;
plot(angles, J(1,1)*deg2rad(angles), 'LineWidth',1.5);
plot(angles, J(2,1)*deg2rad(angles), '--', 'LineWidth',1.5);
if cal.hasExperimentalData
    ex = cal.experimental;
    idx = find(ex.panMask);
    scatter(ex.angleDeg(idx),ex.ex(idx),35,'filled');
    scatter(ex.angleDeg(idx),ex.ey(idx),35,'filled');
    legend('Modelo e_x','Modelo e_y cruzado','Medicion e_x','Medicion e_y','Location','best');
else
    legend('Modelo e_x','Modelo e_y cruzado','Location','best');
end
grid on; xlabel('Desviacion PAN [deg]'); ylabel('Error normalizado');
title('Errores ante desplazamiento PAN');

subplot(2,2,2); hold on;
plot(angles, J(1,2)*deg2rad(angles), 'LineWidth',1.5);
plot(angles, J(2,2)*deg2rad(angles), '--', 'LineWidth',1.5);
if cal.hasExperimentalData
    ex = cal.experimental;
    idx = find(ex.tiltMask);
    scatter(ex.angleDeg(idx),ex.ex(idx),35,'filled');
    scatter(ex.angleDeg(idx),ex.ey(idx),35,'filled');
    legend('Modelo e_x cruzado','Modelo e_y','Medicion e_x','Medicion e_y','Location','best');
else
    legend('Modelo e_x cruzado','Modelo e_y','Location','best');
end
grid on; xlabel('Desviacion TILT [deg]'); ylabel('Error normalizado');
title('Errores ante desplazamiento TILT');

subplot(2,2,3);
bar([J(1,1) J(1,2); J(2,1) J(2,2)]);
set(gca,'XTickLabel',{'e_x','e_y'});
grid on; ylabel('Sensibilidad [1/rad]');
title('Jacobiano empleado en el control');
legend('PAN','TILT','Location','best');

subplot(2,2,4);
if cal.hasExperimentalData && all(isfinite(cal.JMeasured(:)))
    bar([cal.JDesign(:), cal.JMeasured(:)]);
    grid on; ylabel('Sensibilidad [1/rad]');
    xlabel('Coeficiente del Jacobiano');
    set(gca,'XTickLabel',{'J11','J21','J12','J22'});
    title('J del informe frente a J recalculado de CSV');
    legend('J informe','J CSV','Location','best');
else
    axis off;
    text(0.05,0.6,'No hay CSV disponibles para recalcular J.','FontSize',11);
    text(0.05,0.4,'Se utiliza el Jacobiano publicado en el informe.','FontSize',10);
end
saveIfRequested(f2, fullfile(figDir,'02_sensores_jacobiano.png'), p);

% Figura 3: reconstruccion de los ADC del modelo local (no datos medidos).
f3 = figure('Name','Sensores - ADC reconstruido','Color','w','Visible',vis);
subplot(2,1,1);
plot(sweep.angleDeg,sweep.panADC,'LineWidth',1.3); grid on;
xlabel('Desviacion PAN [deg]'); ylabel('ADC reconstruido');
title('PAN: ADC reconstruidos desde el Jacobiano local');
legend('S1','S2','S3','S4','Location','best');
subplot(2,1,2);
plot(sweep.angleDeg,sweep.tiltADC,'LineWidth',1.3); grid on;
xlabel('Desviacion TILT [deg]'); ylabel('ADC reconstruido');
title('TILT: ADC reconstruidos desde el Jacobiano local');
legend('S1','S2','S3','S4','Location','best');
saveIfRequested(f3, fullfile(figDir,'03_sensores_ADC_reconstruidos.png'), p);

end

function saveIfRequested(fig, filename, p)
if p.saveFigures, saveas(fig,filename); end
if p.closeFiguresAfterSaving, close(fig); end
end
function value = onOff(tf)
if tf, value='on'; else, value='off'; end
end
