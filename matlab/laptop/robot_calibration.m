% ============================================================================
%  robot_calibration.m
%
%  Reto: Pick and place usando visión computacional, Raspberry Pi y MATLAB
%  TE2004B Diseño de sistemas embebidos avanzados - Grupo 501
%  Tecnológico de Monterrey, Campus Puebla - Noviembre 2026
%
%  Equipo Origin
%    Luis Fernando Salazar Hernández   A01738527
%    Magdaleno Pérez Olmos             A01739632
%    Fatima Valeria Huerta Cabrera     A01739997
%
%  Profesores
%    Dr. César Torres Huitzil    Módulo 1: Análisis y diseño de algoritmos
%    Dr. David Antonio Torres    Módulo 2: Procesamiento digital de señales
%    Dr. Emmanuel Torres Ríos    Módulo 3: Arquitecturas de memoria compartida
%
%  Calibración mesa -> robot. Relaciona las coordenadas del área de trabajo (mm,
%  medidas desde el borde exterior de las marcas) con las coordenadas cartesianas
%  del Lite 6, leídas en UFACTORY Studio con la pinza tocando cada punto.
%  Ajusta una transformación afín por mínimos cuadrados, reporta el error en los
%  puntos de calibración y en puntos de validación, y guarda el resultado.
%
%  Corre en: MATLAB (laptop). No necesita robot ni cámara conectados.
%  Salidas:  calibracion_robot.mat  (T, para pick_and_place.m)
%            calib_robot.txt        (matriz afín + offsets, para rasp_vision en la Pi)
% ============================================================================
clc;
clear;
close all;


%% 1. Puntos de calibración en el área de trabajo [mm, desde el borde exterior]
% Centros de P1, P2 y P3 y el centro del área
pBorde = [
    9    9;
    241    9;
    241  291;
    125  150
    ];


offsetX = 9;     % borde exterior -> centro de P1 (mitad de la marca de 18 mm)
offsetY = 9;
pMesa = pBorde - [offsetX offsetY];


%% 2. Los mismos puntos en el marco del robot [mm] (UFACTORY Studio: Z = 80, Roll = 180, Pitch = 0, Yaw = 0)
pRobot = [
    389.0  -131.1;   % Esquina 1 [9, 9]
    155.1  -123.0;   % Esquina 2 [241, 9]
    165.0   164.7;   % Esquina 3 [241, 291]
    283.5    16.7    % Centro    [125, 150]
    ];


%% 3. Transformación afín mesa -> robot por mínimos cuadrados
% Absorbe rotación, traslación, escala y el espejo del eje Y del área
T = fitgeotform2d(pMesa, pRobot, 'affine');


%% 4. Error del ajuste en los puntos de calibración
[Xfit, Yfit] = transformPointsForward(T, pMesa(:,1), pMesa(:,2));
errAjuste = hypot(Xfit - pRobot(:,1), Yfit - pRobot(:,2));


disp('--- RESIDUALES EN PUNTOS DE CALIBRACION ---');
disp(table(pBorde(:,1), pBorde(:,2), Xfit, Yfit, errAjuste, ...
    'VariableNames', {'X_borde','Y_borde','X_robot_calc','Y_robot_calc','Error_mm'}));
fprintf('Error promedio de ajuste = %.2f mm\n\n', mean(errAjuste));


%% 5. Validación con puntos que no se usaron en el ajuste
pPruebaBorde = [
    50   50;
    100  100;
    150  150;
    200  200
    ];
pPruebaRobot = [
    348.8  -86.5;
    301.6  -36.8;
    252.1   14.7;
    205.9   70.4
    ];


pPruebaMesa = pPruebaBorde - [offsetX offsetY];
[Xcalc, Ycalc] = transformPointsForward(T, pPruebaMesa(:,1), pPruebaMesa(:,2));
errTotal = hypot(Xcalc - pPruebaRobot(:,1), Ycalc - pPruebaRobot(:,2));


disp('--- VALIDACION CONTRA MEDIDAS ANTERIORES ---');
disp(table(pPruebaBorde(:,1), pPruebaBorde(:,2), errTotal, ...
    'VariableNames', {'X_borde','Y_borde','Error_mm'}));


%% 6. Guardar: .mat para la laptop y .txt para la Pi
save('calibracion_robot.mat', 'T', 'pMesa', 'pRobot');
disp('Nueva calibracion de 4 puntos guardada en calibracion_robot.mat.');

A = T.A;
fid = fopen('calib_robot.txt', 'w');
fprintf(fid, '# calib_robot.txt - matriz afin mesa -> robot\n');
fprintf(fid, '%.10g %.10g %.10g   # A fila\n', A');
fprintf(fid, '%g %g   # offsetX offsetY [mm]\n', offsetX, offsetY);
fclose(fid);