function escenarios = crear_escenarios(p)
%CREAR_ESCENARIOS Construye las cuatro pruebas acordadas.
scenarios = {prueba_pan(p), prueba_tilt(p), ...
             prueba_simultanea(p), prueba_fuente_movil(p)};
escenarios = [scenarios{:}];
end
