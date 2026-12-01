% ============================================================================
%  camera_calibration.m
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
%  Calibración de la cámara para la etapa de laptop. Toma una foto desde la
%  Raspberry Pi, detecta las 4 marcas negras de las esquinas del área de trabajo
%  y calcula la homografía píxel -> mm.
%
%  Corre en: MATLAB (laptop), con la cámara conectada a la Pi (raspi + webcam).
%  Salidas:  calibracion.mat (tform, puntos de las marcas y resolución)
%            captura_calibracion.png
%  Volver a correr cada vez que se mueva el tripié o la cámara.
% ============================================================================
clc; clear; close all;

%% 0. Parámetros
res          = [1600 1200];  % [ancho alto] px; la misma que usa el .elf (YUYV, 5 fps)
W = 232;  H = 282;           % distancia medida centro a centro [mm]: P1->P2 (W), P1->P4 (H)
factorUmbral = 0.55;         % oscuro = factor * brillo del papel
umbralPapel  = 170;          % gris mínimo del papel (bajar a 150 si no se segmenta completo)
diagnostico  = false;        % true = imprime y muestra todas las manchas candidatas

% Marcas en mm: origen en el centro de P1, X hacia P2, Y hacia P4
puntosReales = [0 0; W 0; W H; 0 H];

%% 1. Captura
r = raspi();
cam = webcam(r, 1, sprintf('%dx%d', res(1), res(2)));
for k = 1:5
    img = snapshot(cam);                 % descarta frames mientras ajusta exposición
end
clear cam r                              % libera la cámara para el .elf
imwrite(img, 'captura_calibracion.png');

[altoI, anchoI, ~] = size(img);
if anchoI ~= res(1) || altoI ~= res(2)
    error('La cámara entregó %dx%d, se pidió %dx%d.', anchoI, altoI, res(1), res(2));
end
fprintf('Imagen: %d x %d px\n', anchoI, altoI);

%% 2. Segmentación: manchas oscuras completas que tocan el papel
gris = im2gray(img);

papel = gris > umbralPapel;
papel = bwareafilt(papel, 1);                    % región blanca más grande
papel = imfill(papel, 'holes');                  % incluye marcas dentro del papel

brillo = median(gris(papel));
umbral = factorUmbral * double(brillo);          % se adapta a la iluminación
fprintf('Brillo del papel: %d | umbral de marcas: %.0f\n', brillo, umbral);

% Solo se aceptan manchas oscuras que tocan el papel: la cinta, la mesa y el tripié quedan fuera

oscuro  = imfill(gris < umbral, 'holes');
semilla = oscuro & imdilate(papel, strel('square', 5));
BW = imreconstruct(semilla, oscuro);             % mancha completa aunque toque la orilla
BW = imclearborder(BW);                          % quita lo que toca el borde del frame

areaMin = round(1.6e-5 * altoI * anchoI);        % ~31 px a 1600x1200
areaMax = round(5e-3   * altoI * anchoI);        % ~9600 px a 1600x1200 (marcas de 2 cm ~1200 px)
BW = bwareaopen(BW, areaMin);

%% 3. Candidatos a marca: área, proporción ~1:1 y solidez alta
datos = regionprops(BW, 'Area', 'Centroid', 'BoundingBox', 'Solidity');

centros = [];
for i = 1:numel(datos)
    rel = datos(i).BoundingBox(3) / datos(i).BoundingBox(4);
    pasa = datos(i).Area >= areaMin && datos(i).Area <= areaMax && ...
           rel > 0.6 && rel < 1.4 && datos(i).Solidity > 0.85;
    if diagnostico
        fprintf('(%4.0f,%4.0f) | %5d px | rel %.2f | sol %.2f | %s\n', ...
                datos(i).Centroid, datos(i).Area, rel, datos(i).Solidity, ...
                string(pasa));
    end
    if pasa
        centros = [centros; datos(i).Centroid]; %#ok<AGROW>
    end
end
fprintf('Candidatos encontrados: %d\n', size(centros,1));

if size(centros,1) < 4
    figure; imshow(img);   title('Original: ¿se ven las 4 marcas completas?');
    figure; imshow(papel); title('Zona del papel');
    figure; imshow(BW);    title('Máscara: revisar');
    error('Se detectaron %d candidatos. Se necesitan al menos 4 (pon diagnostico = true).', ...
          size(centros,1));
end

%% 4. Ordenar las esquinas: SI = P1, SD = P2, ID = P3, II = P4
s = centros(:,1) + centros(:,2);     % x+y: mínimo = SI, máximo = ID
d = centros(:,1) - centros(:,2);     % x-y: máximo = SD, mínimo = II
[~, iSI] = min(s);  [~, iID] = max(s);
[~, iSD] = max(d);  [~, iII] = min(d);

idx = [iSI iSD iID iII];
if numel(unique(idx)) < 4
    error('Dos esquinas cayeron en la misma marca: revisa la segmentación.');
end
puntosImagen = centros(idx, :);

%% 5. Homografía píxel -> mm
tform     = fitgeotform2d(puntosImagen, puntosReales, 'projective');
resElf    = res;
puntosElf = puntosImagen;

% Validación: la escala en X y en Y debe coincidir dentro de ~3 %; si no, W o H están mal medidos
P = puntosImagen;
escX = W / mean([hypot(P(2,1)-P(1,1), P(2,2)-P(1,2)), hypot(P(3,1)-P(4,1), P(3,2)-P(4,2))]);
escY = H / mean([hypot(P(4,1)-P(1,1), P(4,2)-P(1,2)), hypot(P(3,1)-P(2,1), P(3,2)-P(2,2))]);
difPct = 100 * abs(escX - escY) / mean([escX escY]);
fprintf('Escala: X = %.3f mm/px, Y = %.3f mm/px (diferencia %.1f %%)\n', escX, escY, difPct);
if difPct > 3
    warning('Escalas X/Y difieren más de 3 %%: revisa W y H medidos.');
end

%% 6. Verificación visual
figure; imshow(img); hold on;
title('Marcas detectadas');
plot(P([1:4 1],1), P([1:4 1],2), 'g-', 'LineWidth', 1);
plot(P(:,1), P(:,2), 'r+', 'MarkerSize', 15, 'LineWidth', 2);
for i = 1:4
    text(P(i,1) + 15, P(i,2), sprintf('P%d', i), 'Color', 'green', 'FontSize', 12);
end
hold off;

if diagnostico
    figure; imshow(papel); title('Zona del papel');
    figure; imshow(BW);    title('Máscara usada');
end

%% 7. Guardar
save('calibracion.mat', 'tform', 'puntosElf', 'puntosReales', 'resElf');
disp('Calibración guardada en calibracion.mat');

% Esquinas en formato para copiar a otros scripts
fprintf('\nquadPx = [ ...\n');
for i = 1:4
    fprintf('    %9.4f  %9.4f; ...\n', P(i,1), P(i,2));
end
fprintf('];\nquadMM = [0 0; %g 0; %g %g; 0 %g];\n', W, W, H, H);
