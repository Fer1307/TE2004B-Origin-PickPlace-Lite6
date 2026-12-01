% ============================================================================
%  camera_pieces.m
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
%  Etapa 1 de visión. Detecta las 7 piezas de colores dentro del área de trabajo
%  y obtiene de cada una su contorno, su centro en píxeles y sus coordenadas en mm.
%  Cada pieza se valida por color (HSV), área contra el STL, coincidencia de su
%  contorno con bordes reales (Sobel) y geometría (solidez y proporción).
%
%  Marco del área: origen en la esquina exterior superior izquierda, X hacia P2,
%  Y hacia P4. Las marcas se detectan en la misma foto, así que no depende de
%  calibracion.mat.
%
%  Corre en: MATLAB (laptop), con la cámara conectada a la Pi.
%  Salidas:  piezas_etapa1.mat, captura_piezas.png
% ============================================================================
clc; clear; close all;

%% 0. Parámetros
% --- Área de trabajo (los mismos valores de camera_calibration.m) ---
res          = [1600 1200];
distX        = 232;          % mm, centro a centro P1 -> P2
distY        = 282;          % mm, centro a centro P1 -> P4
ladoMarca    = 18;           % mm, lado de cada marca
factorUmbral = 0.55;         % marcas: oscuro = factor * brillo del papel
umbralPapel  = 170;
margenArea   = 3;            % mm que se recortan hacia adentro del área (evita la cinta)

% --- Piezas ---
cfg.uBorde   = 55;           % magnitud mínima del gradiente Sobel para contar como borde
cfg.minBorde = 0.20;         % fracción mínima del contorno sobre bordes reales
cfg.tolArea  = 0.50;         % tolerancia de área: ±50 % respecto al STL
cfg.seRadio  = 3;            % cierre morfológico [px]

% Rangos HSV por color [Hmin Hmax Smin Smax Vmin Vmax]; si Hmin > Hmax el rango cruza por 0 (rojo)
cfg.hsv = [ ...
    0.330 0.500  0.35 1.00  0.15 0.95; ... % 1: Verde    -> Rectangulo
    0.955 0.035  0.45 1.00  0.25 1.00; ... % 2: Rojo     -> Cruz
    0.640 0.810  0.16 0.85  0.30 0.95; ... % 3: Morado   -> Pentagono
    0.820 0.954  0.30 1.00  0.35 1.00; ... % 4: Rosa     -> Cuadrado
    0.101 0.210  0.35 1.00  0.40 1.00; ... % 5: Amarillo -> Triangulo
    0.510 0.635  0.40 1.00  0.30 1.00; ... % 6: Azul     -> Estrella
    0.036 0.100  0.50 1.00  0.35 1.00];    % 7: Naranja  -> Circulo

cfg.areaSTL = [720, 720, 859, 784, 499, 540, 1018];   % mm^2, huella de cada pieza vista desde arriba (STL)

nombres    = {'Rectangulo','Cruz','Pentagono','Cuadrado','Triangulo','Estrella','Circulo'};
coloresNom = {'Verde','Rojo','Morado','Rosa','Amarillo','Azul','Naranja'};
coloresPlot = [0.0 0.8 0.3; 1.0 0.1 0.1; 0.6 0.2 1.0; 1.0 0.2 0.7; ...
               0.95 0.75 0.0; 0.0 0.5 1.0; 1.0 0.5 0.0];

c = ladoMarca / 2;
puntosReales = [c c; c+distX c; c+distX c+distY; c c+distY];
anchoArea = distX + ladoMarca;           % 250 mm
altoArea  = distY + ladoMarca;           % 300 mm

%% 1. Captura
r = raspi();
cam = webcam(r, 1, sprintf('%dx%d', res(1), res(2)));
for k = 1:5
    img = snapshot(cam);
end
clear cam r
imwrite(img, 'captura_piezas.png');
[alto, ancho, ~] = size(img);

%% 2. Marcas y homografía píxel -> mm (mismo método que camera_calibration.m)
gris  = im2gray(img);
papel = imfill(bwareafilt(gris > umbralPapel, 1), 'holes');
umbral  = factorUmbral * double(median(gris(papel)));
oscuro  = imfill(gris < umbral, 'holes');
BWm = imreconstruct(oscuro & imdilate(papel, strel('square', 5)), oscuro);
BWm = bwareaopen(imclearborder(BWm), round(1.6e-5 * alto * ancho));

dm = regionprops(BWm, 'Area', 'Centroid', 'BoundingBox', 'Solidity');
cen = zeros(0, 2);
for i = 1:numel(dm)
    rel = dm(i).BoundingBox(3) / dm(i).BoundingBox(4);
    if dm(i).Area <= 5e-3*alto*ancho && rel > 0.6 && rel < 1.4 && dm(i).Solidity > 0.85
        cen(end+1, :) = dm(i).Centroid; %#ok<AGROW>
    end
end
if size(cen, 1) < 4
    error('Solo %d marcas candidatas: revisa iluminación o corre camera_calibration.m con diagnostico.', size(cen,1));
end
s = cen(:,1) + cen(:,2);  d = cen(:,1) - cen(:,2);
[~, a1] = min(s); [~, a2] = max(d); [~, a3] = max(s); [~, a4] = min(d);
if numel(unique([a1 a2 a3 a4])) < 4
    error('Dos esquinas cayeron en la misma marca.');
end
P = cen([a1 a2 a3 a4], :);
tform = fitgeotform2d(P, puntosReales, 'projective');

% Máscara del área de trabajo (recortada margenArea hacia adentro)
m = margenArea;
[ax, ay] = transformPointsInverse(tform, [m anchoArea-m anchoArea-m m], [m m altoArea-m altoArea-m]);
maskArea = poly2mask(ax, ay, alto, ancho);

%% 3. Bordes Sobel en los 3 canales (se toma el máximo); sirven para confirmar contornos
kH = [1 2 1; 0 0 0; -1 -2 -1];  kV = kH';
mag = zeros(alto, ancho);
for ch = 1:3
    C = double(img(:,:,ch));
    mag = max(mag, hypot(conv2(C, kH, 'same'), conv2(C, kV, 'same')));
end
bordesDil = imdilate(mag > cfg.uBorde, strel('disk', 3));

%% 4. Detección: color -> área contra el STL -> bordes -> geometría
hsvImg = rgb2hsv(img);
H = hsvImg(:,:,1);  S = hsvImg(:,:,2);  V = hsvImg(:,:,3);
se = strel('disk', cfg.seRadio);
piezas = struct('id', {}, 'Forma', {}, 'Color', {}, 'x_px', {}, 'y_px', {}, ...
                'x_mm', {}, 'y_mm', {}, 'area_mm2', {}, 'contorno_px', {}, 'BBox', {});

fprintf('\n=== ETAPA 1: DETECCIÓN DE PIEZAS ===\n');
for cI = 1:7
    t = cfg.hsv(cI, :);
    if t(1) <= t(2), mH = (H >= t(1)) & (H <= t(2));
    else,            mH = (H >= t(1)) | (H <= t(2));
    end
    mask = mH & (S >= t(3)) & (S <= t(4)) & (V >= t(5)) & (V <= t(6)) & maskArea;
    mask = imfill(imclose(mask, se), 'holes');
    mask = bwareaopen(mask, 50);

    [L, nObj] = bwlabel(mask);
    if nObj == 0
        fprintf('[FALTA] %-10s (%-8s): 0 regiones del color.\n', nombres{cI}, coloresNom{cI});
        continue
    end
    props = regionprops(L, 'Area', 'Centroid', 'BoundingBox', 'Solidity', ...
                           'MajorAxisLength', 'MinorAxisLength');

    mejorK = 0;  mejorScore = -inf;  motivo = 'área fuera de rango STL';
    for k = 1:nObj
        cxy = props(k).Centroid;

        % Área en mm^2 con la escala local de la homografía (cambia con la perspectiva)
        [x0, y0] = transformPointsForward(tform, cxy(1),     cxy(2));
        [x1, y1] = transformPointsForward(tform, cxy(1) + 1, cxy(2));
        [x2, y2] = transformPointsForward(tform, cxy(1),     cxy(2) + 1);
        mm2PorPx = abs((x1 - x0)*(y2 - y0) - (x2 - x0)*(y1 - y0));
        aMM = props(k).Area * mm2PorPx;
        if abs(aMM - cfg.areaSTL(cI)) > cfg.tolArea * cfg.areaSTL(cI)
            motivo = sprintf('área %.0f mm2 (STL %d)', aMM, cfg.areaSTL(cI));
            continue
        end

        % Confirmación 1: el contorno coincide con bordes reales
        perim = bwperim(L == k);
        coinc = sum(perim(:) & bordesDil(:)) / max(sum(perim(:)), 1);
        if coinc < cfg.minBorde
            motivo = sprintf('bordes débiles (%.2f)', coinc);
            continue
        end

        % Confirmación 2: geometría compatible con la figura
        if ~validarGeometria(cI, props(k))
            motivo = sprintf('geometría (Sol=%.2f, Asp=%.2f)', props(k).Solidity, ...
                             props(k).MajorAxisLength / max(props(k).MinorAxisLength, 1));
            continue
        end

        score = coinc - abs(aMM - cfg.areaSTL(cI)) / cfg.areaSTL(cI);
        if score > mejorScore
            mejorScore = score;  mejorK = k;
            mejor = struct('x', x0, 'y', y0, 'a', aMM);
        end
    end

    if mejorK == 0
        fprintf('[FALTA] %-10s (%-8s): rechazada por %s.\n', nombres{cI}, coloresNom{cI}, motivo);
        continue
    end

    p = props(mejorK);
    B = bwboundaries(L == mejorK, 'noholes');
    piezas(end+1) = struct( ...
        'id', cI, 'Forma', nombres{cI}, 'Color', coloresNom{cI}, ...
        'x_px', p.Centroid(1), 'y_px', p.Centroid(2), ...
        'x_mm', mejor.x, 'y_mm', mejor.y, 'area_mm2', mejor.a, ...
        'contorno_px', B{1}, 'BBox', p.BoundingBox); %#ok<SAGROW>

    fprintf('[ OK  ] %-10s (%-8s) | centro = (%6.1f, %6.1f) mm | área %4.0f mm2 (STL %d)\n', ...
        nombres{cI}, coloresNom{cI}, mejor.x, mejor.y, mejor.a, cfg.areaSTL(cI));
end

%% 5. Figura
figure('Name', 'Etapa 1: piezas'); imshow(img); hold on;
plot(ax([1:4 1]), ay([1:4 1]), 'c-', 'LineWidth', 1.5);            % área de búsqueda
plot(P(:,1), P(:,2), 'g+', 'MarkerSize', 12, 'LineWidth', 2);      % marcas
for i = 1:numel(piezas)
    col = coloresPlot(piezas(i).id, :);
    Bc  = piezas(i).contorno_px;
    plot(Bc(:,2), Bc(:,1), '-', 'Color', col, 'LineWidth', 2);     % contorno
    plot(piezas(i).x_px, piezas(i).y_px, 'w+', 'MarkerSize', 12, 'LineWidth', 2);
    text(piezas(i).x_px + 14, piezas(i).y_px, ...
         sprintf('%s\n(%.1f, %.1f)', piezas(i).Forma, piezas(i).x_mm, piezas(i).y_mm), ...
         'Color', 'k', 'BackgroundColor', 'w', 'FontSize', 8, 'FontWeight', 'bold');
end
title(sprintf('Etapa 1: %d / 7 piezas | mm desde la esquina sup-izq del área', numel(piezas)));
hold off;

%% 6. Guardar
save('piezas_etapa1.mat', 'piezas', 'tform', 'P', 'puntosReales');
fprintf('\nGuardado en piezas_etapa1.mat (%d/7 piezas).\n', numel(piezas));

%% Funciones
function ok = validarGeometria(id, p)
sol = p.Solidity;
asp = p.MajorAxisLength / max(p.MinorAxisLength, 1);
switch id
    case 1                 % Rectángulo 36x20: alargado y convexo
        ok = sol > 0.84 && asp > 1.35 && asp < 2.30;
    case {2, 6}            % Cruz y estrella: cóncavas
        ok = sol > 0.40 && sol < 0.88 && asp < 1.40;
    case {3, 4, 5, 7}      % Pentágono, cuadrado, triángulo, círculo: compactas y convexas
        ok = sol > 0.82 && asp < 1.35;
    otherwise
        ok = false;
end
end
