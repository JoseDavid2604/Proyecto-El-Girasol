function graficar_motores(p, R)
%GRAFICAR_MOTORES Grafica la respuesta individual de los dos actuadores.
figDir = fullfile(p.outputDir,'Figuras');
if p.saveFigures && exist(figDir,'dir') ~= 7, mkdir(figDir); end
if p.showFigures, vis='on'; else, vis='off'; end

fig = figure('Name','Motores - respuesta al escalon','Color','w','Visible',vis);
subplot(2,1,1);
plot(R.t,rad2deg(R.reference(1,:)),'k--','LineWidth',1.3); hold on;
plot(R.t,rad2deg(R.theta(1,:)),'LineWidth',1.7);
grid on; xlabel('Tiempo [s]'); ylabel('Angulo [deg]');
title('Motor PAN - escalon de posicion de 5 grados');
legend('Referencia enviada al AX-12A','Posicion modelada','Location','best');
subplot(2,1,2);
plot(R.t,rad2deg(R.reference(2,:)),'k--','LineWidth',1.3); hold on;
plot(R.t,rad2deg(R.theta(2,:)),'LineWidth',1.7);
grid on; xlabel('Tiempo [s]'); ylabel('Angulo [deg]');
title('Motor TILT - escalon de posicion de 5 grados');
legend('Referencia enviada al AX-12A','Posicion modelada','Location','best');
if p.saveFigures, saveas(fig,fullfile(figDir,'04_respuesta_individual_motores.png')); end
if p.closeFiguresAfterSaving, close(fig); end
end
