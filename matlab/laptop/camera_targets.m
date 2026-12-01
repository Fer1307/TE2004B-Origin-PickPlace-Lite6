% ============================================================================
%  camera_targets.m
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
%  Etapa 2 de visión (laptop). Además de las piezas sueltas, detecta la charola
%  negra, su posición y su orientación, y calcula a dónde va cada pieza:
%    - Charola: la mancha oscura y poco saturada de ~210 x 110 mm; su ángulo sale
%      del rectángulo de área mínima del contorno. El sentido (0 o 180°) se decide
%      con la esquina marcada en blanco y la cavidad naranja.
%    - Destinos: centro de cada cavidad a partir de su posición en el STL.
%    - Piezas: color + área + bordes + geometría, y su ángulo con el armónico de
%      simetría del contorno. dAng_mesa es el giro que necesita para entrar.
%
%  Corre en: MATLAB (laptop), con la cámara conectada a la Pi.
%  Salidas:  vision_completa.mat, captura_completa.png
% ============================================================================
clc; clear; close all;

%% 0. Parámetros
res          = [1600 1200];  % px
distX        = 232;          % mm, centro a centro P1 -> P2
distY        = 282;          % mm, centro a centro P1 -> P4
ladoMarca    = 18;           % mm
factorUmbral = 0.55;         % marcas: oscuro = factor * brillo del papel
umbralPapel  = 170;          % gris mínimo del papel
margenArea   = 3;            % mm que se recortan hacia adentro del área (evita la cinta)

largoCharola = 210;          % mm
anchoCharola = 110;          % mm

cfg.uBorde   = 55;           % magnitud mínima del gradiente Sobel para contar como borde
cfg.minBorde = 0.20;         % fracción mínima del contorno que debe caer sobre bordes reales
cfg.tolArea  = 0.50;         % tolerancia de área: ±50 % respecto al STL
cfg.seRadio  = 3;            % px, cierre morfológico de cada máscara de color
% Rangos HSV [Hmin Hmax Smin Smax Vmin Vmax]; el orden de las filas es el de "nombres"
cfg.hsv = [ ...
    0.330 0.500  0.35 1.00  0.15 0.95; ...
    0.955 0.035  0.45 1.00  0.25 1.00; ...
    0.640 0.810  0.16 0.85  0.30 0.95; ...
    0.820 0.954  0.30 1.00  0.35 1.00; ...
    0.101 0.210  0.35 1.00  0.40 1.00; ...
    0.510 0.635  0.40 1.00  0.30 1.00; ...
    0.036 0.100  0.50 1.00  0.35 1.00];
cfg.areaSTL = [720, 720, 859, 784, 499, 540, 1018];   % mm^2, huella de cada pieza (STL)

nombres     = {'Rectangulo','Cruz','Pentagono','Cuadrado','Triangulo','Estrella','Circulo'};
coloresNom  = {'Verde','Rojo','Morado','Rosa','Amarillo','Azul','Naranja'};
coloresPlot = [0.0 0.8 0.3; 1.0 0.1 0.1; 0.6 0.2 1.0; ...
               1.0 0.2 0.7; 0.95 0.75 0.0; 0.0 0.5 1.0; 1.0 0.5 0.0];

% Centro de cada cavidad en el marco de la charola [mm]: (a lo largo, a lo ancho)
offsetsSTL = [ ...
    -25  -27;
     25  -27;
     75  -27;
    -75   27;
    -25   27;
     25   27;
     75   27];

periodosSym = [180, 90, 72, 90, 120, 72, 360];   % grados en que cada figura se repite

c = ladoMarca / 2;
puntosReales = [c c; c+distX c; c+distX c+distY; c c+distY];
anchoArea = distX + ladoMarca;
altoArea  = distY + ladoMarca;

%% 1. Captura
r = raspi();
cam = webcam(r, 1, sprintf('%dx%d', res(1), res(2)));
for k = 1:5
    img = snapshot(cam);              % se descartan cuadros mientras se ajusta la exposición
end
clear cam r                           % libera la cámara
imwrite(img, 'captura_completa.png');
[alto, ancho, ~] = size(img);

%% 2. Marcas de esquina y homografia pixel -> mm
gris  = im2gray(img);
papel = imfill(bwareafilt(gris > umbralPapel, 1), 'holes');
if ~any(papel(:))
    error('No se detecto el papel blanco.');
end
medPapel = double(median(gris(papel & gris > umbralPapel)));   % referencia de brillo para los umbrales
umbral   = factorUmbral * medPapel;
oscuro   = imfill(gris < umbral, 'holes');
BWm = imreconstruct(oscuro & imdilate(papel, strel('square', 5)), oscuro);
BWm = bwareaopen(imclearborder(BWm), round(1.6e-5 * alto * ancho));

dm = regionprops(BWm, 'Area','Centroid','BoundingBox','Solidity');
cen = zeros(0,2);
for i = 1:numel(dm)
    rel = dm(i).BoundingBox(3) / dm(i).BoundingBox(4);
    if dm(i).Area <= 5e-3*alto*ancho && rel > 0.6 && rel < 1.4 && dm(i).Solidity > 0.85
        cen(end+1,:) = dm(i).Centroid; %#ok<AGROW>
    end
end
if size(cen,1) < 4
    error('Solo %d marcas candidatas.', size(cen,1));
end
s = cen(:,1) + cen(:,2); d = cen(:,1) - cen(:,2);
[~,a1] = min(s); [~,a2] = max(d); [~,a3] = max(s); [~,a4] = min(d);
if numel(unique([a1 a2 a3 a4])) < 4
    error('Dos esquinas cayeron en la misma marca.');
end
P = cen([a1 a2 a3 a4], :);
tform = fitgeotform2d(P, puntosReales, 'projective');

m = margenArea;
[ax,ay] = transformPointsInverse(tform, ...
    [m anchoArea-m anchoArea-m m], [m m altoArea-m altoArea-m]);
maskArea = poly2mask(ax, ay, alto, ancho);

%% 3. Charola: posición, orientación y sentido
hsvImg = rgb2hsv(img);
H = hsvImg(:,:,1); S = hsvImg(:,:,2); V = hsvImg(:,:,3);

% Se excluyen las marcas (también son negras) con un disco de 45 px alrededor de cada una
[XX, YY] = meshgrid(1:ancho, 1:alto);
maskSinMarcas = maskArea;
for k = 1:4
    maskSinMarcas = maskSinMarcas & (hypot(XX - P(k,1), YY - P(k,2)) > 45);
end

maskNegra = maskSinMarcas & (double(gris) < 0.72 * medPapel) & (S < 0.30);   % oscuro y sin color
maskNegra = imfill(imclose(maskNegra, strel('disk', 7)), 'holes');
maskNegra = imopen(maskNegra, strel('disk', 5));
maskNegra = bwareaopen(maskNegra, 2500);

[Lc, nC] = bwlabel(maskNegra);
if nC == 0
    error('No se detecto la charola negra.');
end

% Se elige la región cuya área en mm^2 se parece más a 210 x 110
propsC = regionprops(Lc, 'Area','Centroid','Solidity');
areaNominal = largoCharola * anchoCharola;
mejorIdx = 0; mejorDiff = inf;
for k = 1:nC
    cxy = propsC(k).Centroid;
    [x0,y0] = transformPointsForward(tform, cxy(1), cxy(2));
    [x1,y1] = transformPointsForward(tform, cxy(1)+1, cxy(2));
    [x2,y2] = transformPointsForward(tform, cxy(1), cxy(2)+1);
    aMM = propsC(k).Area * abs((x1-x0)*(y2-y0) - (x2-x0)*(y1-y0));
    if propsC(k).Solidity > 0.85 && abs(aMM - areaNominal) < 0.35 * areaNominal
        if abs(aMM - areaNominal) < mejorDiff
            mejorDiff = abs(aMM - areaNominal);
            mejorIdx = k;
        end
    end
end
if mejorIdx == 0
    error('Ninguna region coincide con 210x110 mm.');
end

maskCharola = (Lc == mejorIdx);
Bc = bwboundaries(maskCharola, 'noholes');
[xb, yb] = transformPointsForward(tform, Bc{1}(:,2), Bc{1}(:,1));
[centroCharola_mm, uLargo, vAncho, largoDet, anchoDet] = rectanguloMinimoMM(xb, yb);

% El rectángulo da el eje largo, pero no el sentido. Se comparan los dos extremos posibles:
% la esquina con la marca blanca (Wmap alto: brillante y sin color) y la cavidad naranja
% (saturación alta). El extremo con mayor puntaje fija el sentido de uLargo.
hl = largoCharola / 2; ha = anchoCharola / 2;
Wmap = V .* (1 - S);

pEsqA  = centroCharola_mm - (hl - 6)*uLargo - (ha - 6)*vAncho;
pEsqB  = centroCharola_mm + (hl - 6)*uLargo + (ha - 6)*vAncho;
pCircA = centroCharola_mm + 75*uLargo + 27*vAncho;
pCircB = centroCharola_mm - 75*uLargo - 27*vAncho;

[uEA, vEA] = transformPointsInverse(tform, pEsqA(1),  pEsqA(2));
[uEB, vEB] = transformPointsInverse(tform, pEsqB(1),  pEsqB(2));
[uCA, vCA] = transformPointsInverse(tform, pCircA(1), pCircA(2));
[uCB, vCB] = transformPointsInverse(tform, pCircB(1), pCircB(2));

scoreA = mediaDisco(Wmap, XX, YY, uEA, vEA, 12) + mediaDisco(S, XX, YY, uCA, vCA, 20);
scoreB = mediaDisco(Wmap, XX, YY, uEB, vEB, 12) + mediaDisco(S, XX, YY, uCB, vCB, 20);

if scoreB > scoreA
    uLargo = -uLargo;
    vAncho = -vAncho;
    pMarca = pEsqB;
else
    pMarca = pEsqA;
end
anguloCharola_deg = atan2d(uLargo(2), uLargo(1));

charolaMM = [ ...
    centroCharola_mm - hl*uLargo - ha*vAncho;
    centroCharola_mm + hl*uLargo - ha*vAncho;
    centroCharola_mm + hl*uLargo + ha*vAncho;
    centroCharola_mm - hl*uLargo + ha*vAncho];
[bx, by] = transformPointsInverse(tform, charolaMM(:,1), charolaMM(:,2));
[cx_px, cy_px] = transformPointsInverse(tform, centroCharola_mm(1), centroCharola_mm(2));
[mx_px, my_px] = transformPointsInverse(tform, pMarca(1), pMarca(2));

% Las piezas se buscan fuera de la charola (detectada y nominal) con 6 px de margen
maskCharolaNom = poly2mask(bx, by, alto, ancho);
maskPiezas = maskArea & ~imdilate(maskCharola | maskCharolaNom, strel('disk', 6));

fprintf('\n=== CHAROLA ===\n');
fprintf('Centro: (%.1f, %.1f) mm | Angulo: %.1f deg | Medido: %.1f x %.1f mm\n', ...
    centroCharola_mm(1), centroCharola_mm(2), anguloCharola_deg, largoDet, anchoDet);

%% 4. Destinos: centro de cada cavidad en mm del área
Xd = zeros(7,1); Yd = zeros(7,1);
for k = 1:7
    pDest = centroCharola_mm + offsetsSTL(k,1)*uLargo + offsetsSTL(k,2)*vAncho;
    Xd(k) = pDest(1); Yd(k) = pDest(2);
end
[ud, vd] = transformPointsInverse(tform, Xd, Yd);

destinos = struct('id',{},'Forma',{},'x_px',{},'y_px',{},'x_mm',{},'y_mm',{},'ang_deg',{});
for k = 1:7
    destinos(k) = struct('id',k,'Forma',nombres{k}, ...
        'x_px',ud(k),'y_px',vd(k),'x_mm',Xd(k),'y_mm',Yd(k),'ang_deg',anguloCharola_deg); %#ok<SAGROW>
end

%% 5. Bordes Sobel en los 3 canales (se toma el máximo)
kH = [1 2 1; 0 0 0; -1 -2 -1]; kV = kH';
mag = zeros(alto, ancho);
for ch = 1:3
    C = double(img(:,:,ch));
    mag = max(mag, hypot(conv2(C, kH, 'same'), conv2(C, kV, 'same')));
end
bordesDil = imdilate(mag > cfg.uBorde, strel('disk', 3));

%% 6. Piezas sueltas: detección, ángulo y giro para encajar
se = strel('disk', cfg.seRadio);
piezas = struct('id',{},'Forma',{},'Color',{},'x_px',{},'y_px',{}, ...
                'x_mm',{},'y_mm',{},'ang_deg',{},'dAng_mesa',{}, ...
                'area_mm2',{},'contorno_px',{},'BBox',{});

fprintf('\n=== PIEZAS Y ANGULOS ===\n');
for cI = 1:7
    t = cfg.hsv(cI,:);
    if t(1) <= t(2), mH = (H >= t(1)) & (H <= t(2));
    else,            mH = (H >= t(1)) | (H <= t(2));
    end
    mask = mH & (S >= t(3)) & (S <= t(4)) & (V >= t(5)) & (V <= t(6)) & maskPiezas;
    mask = imfill(imclose(mask, se), 'holes') & maskPiezas;
    mask = bwareaopen(mask, 50);

    [L, nObj] = bwlabel(mask);
    if nObj == 0
        fprintf('[FALTA] %-10s (%-8s)\n', nombres{cI}, coloresNom{cI});
        continue
    end
    props = regionprops(L, 'Area','Centroid','BoundingBox','Solidity', ...
                           'MajorAxisLength','MinorAxisLength');
    mejorK = 0; mejorScore = -inf;
    for k = 1:nObj
        cxy = props(k).Centroid;
        [x0,y0] = transformPointsForward(tform, cxy(1), cxy(2));
        [x1,y1] = transformPointsForward(tform, cxy(1)+1, cxy(2));
        [x2,y2] = transformPointsForward(tform, cxy(1), cxy(2)+1);
        aMM = props(k).Area * abs((x1-x0)*(y2-y0) - (x2-x0)*(y1-y0));
        if abs(aMM - cfg.areaSTL(cI)) > cfg.tolArea * cfg.areaSTL(cI), continue; end
        perim = bwperim(L == k);
        coinc = sum(perim(:) & bordesDil(:)) / max(sum(perim(:)), 1);
        if coinc < cfg.minBorde || ~validarGeometria(cI, props(k)), continue; end
        % Entre varias candidatas gana la de mejores bordes y área más cercana al STL
        score = coinc - abs(aMM - cfg.areaSTL(cI)) / cfg.areaSTL(cI);
        if score > mejorScore
            mejorScore = score; mejorK = k;
            mejor = struct('x', x0, 'y', y0, 'a', aMM);
        end
    end
    if mejorK == 0
        fprintf('[FALTA] %-10s (%-8s)\n', nombres{cI}, coloresNom{cI});
        continue
    end

    p = props(mejorK);
    B = bwboundaries(L == mejorK, 'noholes');
    [xCont, yCont] = transformPointsForward(tform, B{1}(:,2), B{1}(:,1));
    angPieza = calcularAnguloPieza(cI, xCont, yCont, mejor.x, mejor.y);

    if cI == 7                       % el círculo entra con cualquier giro
        dAng = 0;
    else
        dAng = wrapSym(anguloCharola_deg - angPieza, periodosSym(cI));
    end

    piezas(end+1) = struct( ...
        'id', cI, 'Forma', nombres{cI}, 'Color', coloresNom{cI}, ...
        'x_px', p.Centroid(1), 'y_px', p.Centroid(2), ...
        'x_mm', mejor.x, 'y_mm', mejor.y, ...
        'ang_deg', angPieza, 'dAng_mesa', dAng, ...
        'area_mm2', mejor.a, 'contorno_px', B{1}, 'BBox', p.BoundingBox); %#ok<SAGROW>

    fprintf('[ OK  ] %-10s X=%6.1f Y=%6.1f mm | ang=%+6.1f° | giro=%+6.1f°\n', ...
        nombres{cI}, mejor.x, mejor.y, angPieza, dAng);
end

%% 7. Figura: área, charola y su sentido, destinos y ángulo de cada pieza
figure('Name', 'PIEZAS + CHAROLA + ANGULOS'); imshow(img); hold on;
plot(ax([1:4 1]), ay([1:4 1]), 'c-', 'LineWidth', 1.5);
plot([bx; bx(1)], [by; by(1)], 'g-', 'LineWidth', 2.5);
plot(mx_px, my_px, 'yo', 'MarkerSize', 12, 'LineWidth', 2.5);
plot(cx_px, cy_px, 'md', 'MarkerSize', 10, 'MarkerFaceColor', 'm');

pEje = centroCharola_mm + 45*uLargo;
[ex, ey] = transformPointsInverse(tform, pEje(1), pEje(2));
quiver(cx_px, cy_px, ex - cx_px, ey - cy_px, 0, 'm', 'LineWidth', 2.5, 'MaxHeadSize', 0.4);

for k = 1:7
    plot(destinos(k).x_px, destinos(k).y_px, 'r+', 'MarkerSize', 11, 'LineWidth', 2);
end
for i = 1:numel(piezas)
    col = coloresPlot(piezas(i).id, :);
    Bc = piezas(i).contorno_px;
    plot(Bc(:,2), Bc(:,1), '-', 'Color', col, 'LineWidth', 2);
    plot(piezas(i).x_px, piezas(i).y_px, 'w+', 'MarkerSize', 10, 'LineWidth', 2);
    pF = [piezas(i).x_mm, piezas(i).y_mm] + 18*[cosd(piezas(i).ang_deg), sind(piezas(i).ang_deg)];
    [fx, fy] = transformPointsInverse(tform, pF(1), pF(2));
    quiver(piezas(i).x_px, piezas(i).y_px, fx - piezas(i).x_px, fy - piezas(i).y_px, ...
        0, 'y', 'LineWidth', 2, 'MaxHeadSize', 0.6);
    text(piezas(i).x_px + 10, piezas(i).y_px, ...
        sprintf('%s\n(%.1f,%.1f) %+.0f°', piezas(i).Forma, piezas(i).x_mm, piezas(i).y_mm, piezas(i).dAng_mesa), ...
        'Color', 'k', 'BackgroundColor', 'w', 'FontSize', 8, 'FontWeight', 'bold');
end
title(sprintf('%d/7 piezas | Charola %.1f°', numel(piezas), anguloCharola_deg));
hold off;

save('vision_completa.mat', 'piezas', 'destinos', 'centroCharola_mm', ...
     'anguloCharola_deg', 'uLargo', 'vAncho', 'tform', 'P');

%% Funciones
function val = mediaDisco(M, XX, YY, cx, cy, r)
% Promedio de M dentro del disco de radio r [px] centrado en (cx, cy)
mask = hypot(XX - cx, YY - cy) <= r;
if any(mask(:))
    val = mean(M(mask));
else
    val = 0;
end
end

function angPieza = calcularAnguloPieza(id, xb, yb, cx, cy)
% Ángulo de la pieza a partir de su contorno en mm.
%   Rectángulo: eje principal con momentos de segundo orden.
%   Resto: fase del armónico N (simetría de la figura) del radio r(theta),
%   ponderado por el ángulo que cubre cada punto del contorno.
dx = xb - cx; dy = yb - cy;
if id == 7
    angPieza = 0; return;
end
if id == 1
    angRaw = atan2d(2*sum(dx.*dy), sum(dx.^2) - sum(dy.^2)) / 2;
    angPieza = wrapSym(angRaw - 90, 180);
    return;
end
Nmap   = [2, 4, 5, 4, 3, 5];
offMap = [90, 0, 0, 45, 0, 0];
perMap = [180, 90, 72, 90, 120, 72];
N = Nmap(id);

th = atan2(dy, dx);
r  = hypot(dx, dy);
dth = abs(atan2(sin(diff([th; th(1)])), cos(diff([th; th(1)]))));
rMean = sum(r .* dth) / max(sum(dth), eps);
C = sum((r - rMean) .* dth .* exp(1i * N * th));
angRaw = atan2d(imag(C), real(C)) / N;
angPieza = wrapSym(angRaw - offMap(id), perMap(id));
end

function a = wrapSym(ang, periodo)
% Lleva el ángulo al intervalo [-periodo/2, periodo/2)
a = mod(ang + periodo/2, periodo) - periodo/2;
end

function [centro, uLargo, vAncho, largo, ancho] = rectanguloMinimoMM(x, y)
% Rectángulo de área mínima: se prueba cada arista de la envolvente convexa como base
k = convhull(x, y);
xh = x(k(1:end-1)); yh = y(k(1:end-1));
n = numel(xh); mejorArea = inf;
for i = 1:n
    j = mod(i, n) + 1;
    ang = atan2(yh(j) - yh(i), xh(j) - xh(i));
    ca = cos(ang); sa = sin(ang);
    xr = ca*xh + sa*yh; yr = -sa*xh + ca*yh;
    area = (max(xr) - min(xr)) * (max(yr) - min(yr));
    if area < mejorArea
        mejorArea = area; bestAng = ang;
        minX = min(xr); maxX = max(xr); minY = min(yr); maxY = max(yr);
    end
end
ca = cos(bestAng); sa = sin(bestAng);
cx_r = 0.5*(minX + maxX); cy_r = 0.5*(minY + maxY);
centro = [ca*cx_r - sa*cy_r, sa*cx_r + ca*cy_r];
dx = maxX - minX; dy = maxY - minY;
if dx >= dy
    largo = dx; ancho = dy; uLargo = [ca, sa];
else
    largo = dy; ancho = dx; uLargo = [-sa, ca];
end
vAncho = [-uLargo(2), uLargo(1)];
end

function ok = validarGeometria(id, p)
% Solidez y proporción esperadas: 1 rectángulo alargado, {2,6} cruz y estrella cóncavas,
% el resto compactas y convexas
sol = p.Solidity;
asp = p.MajorAxisLength / max(p.MinorAxisLength, 1);
switch id
    case 1,         ok = sol > 0.84 && asp > 1.35 && asp < 2.30;
    case {2, 6},    ok = sol > 0.40 && sol < 0.88 && asp < 1.40;
    case {3,4,5,7}, ok = sol > 0.82 && asp < 1.35;
    otherwise,      ok = false;
end
end