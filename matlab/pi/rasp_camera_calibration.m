function rasp_camera_calibration() %#codegen
% ============================================================================
%  rasp_camera_calibration.m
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
%  Calibración de la cámara en la Raspberry Pi (etapa 2). Detecta las 4 marcas
%  negras de 18 mm, calcula la homografía píxel -> mm y el recorte (ROI) del área
%  de trabajo, y los guarda para rasp_vision. Solo se corre cuando se mueve el
%  tripié o la cámara.
%
%  En la laptop (Run): solo compila y deja el .elf en la Pi; no lo ejecuta.
%  En la Pi (SSH):     DISPLAY=:0 $(find ~/MATLAB_ws -name rasp_camera_calibration.elf | head -1)
%
%  Al correr: fija exposición y balance de blancos (v4l2-ctl), toma una foto,
%  detecta las marcas y muestra el resultado tMostrar s en el monitor de la Pi
%  (cruces verdes = marcas, recuadro cian = recorte, borde rojo = no hubo 4 marcas).
%  Escribe:   ~/pickplace/calib_cam.txt y calib_cam.ppm
%  Salida:    0 = OK, 1 = no encontró las 4 marcas o no pudo escribir
%
%  Marco del área: origen en la esquina exterior superior izquierda, X hacia P2,
%  Y hacia P4, en mm (el mismo de pick_and_place.m).
% ============================================================================

%% ===================== PARÁMETROS =====================
res          = [1600 1200];       % [ancho alto] px; debe ser la misma en rasp_vision
distX        = 232;               % mm, centro a centro P1 -> P2
distY        = 282;               % mm, centro a centro P1 -> P4
ladoMarca    = 18;                % mm, lado de cada marca
fOscuro      = 0.45;              % marca = más oscura que fOscuro * brillo de referencia
fAnillo      = 0.75;              % alrededor de la marca debe haber papel: > fAnillo * referencia
areaMarcaPx  = [500 2600];        % px a 1600x1200 (marca de 18 mm ~1200 px)
margenROI    = 25;                % px extra alrededor de las marcas
nDescartar   = 10;                % cuadros a tirar después de fijar la exposición
% ---------- Cámara (se fijan en cada corrida para que todas las fotos salgan iguales) ----------
camDev       = '/dev/video0';     % webcam(r, 1) = primera cámara
exposicion   = 300;               % 0.1 ms (300 = 30 ms). 0 = automática. Referencia ideal: 170-240
tempBlanco   = 4500;              % K. 0 = balance de blancos automático
tMostrar     = 10;                % s que se muestra la foto con el resultado
rutaBase     = '/home/origin_labs/pickplace/';

c = ladoMarca / 2;
puntosReales = [c c; c+distX c; c+distX c+distY; c c+distY];   % centros de P1..P4 en mm

%% ===================== PARTE 1: LAPTOP (solo genera el .elf) =====================
if coder.target('MATLAB')
    board = targetHardware('Raspberry Pi');
    board.DeviceAddress = '10.50.126.210';
    board.Username      = 'origin_labs';
    board.Password      = getenv('PI_PASS');      % se define con setenv('PI_PASS', ...) en la consola
    board.BuildAction   = 'Build';             % solo compila; se corre por SSH
    deploy(board, mfilename);
    fprintf('Listo. En la Pi por SSH:\n  DISPLAY=:0 $(find ~/MATLAB_ws -name rasp_camera_calibration.elf | head -1)\n');
    return
end

%% ===================== PARTE 2: RASPBERRY PI (.elf) =====================
r = raspi();
w = webcam(r, 1, '1600x1200');
img = snapshot(w);                               % abre el flujo (la librería puede reiniciar controles)
fijarCamara(camDev, exposicion, tempBlanco);     % por eso se fijan DESPUÉS de abrir la cámara
for k = 2:nDescartar                             % tira cuadros mientras se aplica la exposición
    img = snapshot(w);
end

% ---- 1) Una sola foto -> detección ----
[ok, P, roi, brillo, nCand, difPct] = detectarMarcas(img, fOscuro, fAnillo, ...
    areaMarcaPx, margenROI, distX, distY);
g = rgb2gray(img);
fprintf('Diagnostico: exposicion %d | gris medio %.0f | gris max %d | brillo ref %.0f | candidatas %d\n', ...
    int32(exposicion), mean(double(g(:))), int32(max(g(:))), brillo, int32(nCand));
if brillo < 120
    fprintf('  -> imagen oscura: sube "exposicion" (p. ej. %d)\n', int32(round(exposicion * 1.3)));
elseif brillo > 245
    fprintf('  -> papel casi quemado: baja "exposicion" (p. ej. %d)\n', int32(round(exposicion * 0.75)));
end
out = dibujarResultado(img, ok, P, roi);
guardarPPM([rutaBase 'calib_cam.ppm'], out);

if ~ok
    fprintf('ERROR: %d marcas candidatas (se necesitan 4 que formen el rectangulo). Revisa que nada las tape.\n', int32(nCand));
    mostrar(r, out, tMostrar);                   % borde rojo en el monitor
    salir(int32(1));
    return
end
if difPct > 3
    fprintf('AVISO: escalas X/Y difieren %.1f %% (revisa distX/distY o la inclinacion de la camara)\n', difPct);
end

% ---- 2) calib_cam.txt (se escribe en .tmp y se renombra: nunca queda a medias) ----
H = homografia(P, puntosReales);                 % píxel -> mm
rutaTmp = [rutaBase 'calib_cam.tmp'];
rutaTxt = [rutaBase 'calib_cam.txt'];
fid = fopen(rutaTmp, 'w');
if fid < 0
    fprintf('ERROR: no se pudo escribir %s\n', rutaTmp);
    salir(int32(1));
    return
end
fprintf(fid, '# calib_cam.txt - generado por rasp_camera_calibration (no editar a mano)\n');
fprintf(fid, '%d %d                # resolucion [ancho alto] px\n', int32(res(1)), int32(res(2)));
for i = 1:4
    fprintf(fid, '%.4f %.4f        # P%d centro de marca [px]\n', P(i,1), P(i,2), int32(i));
end
for i = 1:3
    fprintf(fid, '%.10g %.10g %.10g   # H fila %d (px -> mm)\n', H(i,1), H(i,2), H(i,3), int32(i));
end
fprintf(fid, '%d %d %d %d          # ROI [x0 y0 x1 y1] px\n', ...
    int32(roi(1)), int32(roi(2)), int32(roi(3)), int32(roi(4)));
fprintf(fid, '%.1f %.2f            # diagnostico: brillo ref, dif. escala X/Y [%%]\n', brillo, difPct);
fclose(fid);
renombrar(rutaTmp, rutaTxt);
fprintf('OK: calibracion guardada | ROI %dx%d px | dif. escala %.1f %%\n', ...
    int32(roi(3)-roi(1)+1), int32(roi(4)-roi(2)+1), difPct);

% ---- 3) Muestra la foto capturada con el resultado ----
mostrar(r, out, tMostrar);
salir(int32(0));
end

function fijarCamara(dev, expo, temp)
% Fija exposición y balance de blancos con v4l2-ctl (0 = dejar automático)
if expo > 0
    cmdE = sprintf('v4l2-ctl -d %s -c auto_exposure=1 -c exposure_time_absolute=%d', dev, int32(expo));
else
    cmdE = sprintf('v4l2-ctl -d %s -c auto_exposure=3', dev);
end
if temp > 0
    cmdW = sprintf('v4l2-ctl -d %s -c white_balance_automatic=0 -c white_balance_temperature=%d', dev, int32(temp));
else
    cmdW = sprintf('v4l2-ctl -d %s -c white_balance_automatic=1', dev);
end
ejecutarShell(cmdE);
ejecutarShell(cmdW);
end

function ejecutarShell(cmd)
if coder.target('MATLAB')
    system(cmd);
else
    coder.cinclude('stdlib.h');
    coder.ceval('system', [cmd char(0)]);
end
end

function mostrar(r, out, t)
% Muestra la imagen (a media resolución) en el monitor de la Pi durante t segundos
peq = out(1:2:end, 1:2:end, :);
tic;
while toc < t
    displayImage(r, peq, 'Title', 'Calibracion de camara');
    pause(0.2);
end
end

function out = dibujarResultado(img, ok, P, roi)
% Verde = marcas, cian = recorte; si no hay 4 marcas, borde rojo en toda la imagen
out = img;
[h, w, ~] = size(img);
if ok
    for i = 1:4
        out = dibujarCruz(out, P(i,1), P(i,2), uint8([0 255 0]));
    end
    esq = [roi(1) roi(2); roi(3) roi(2); roi(3) roi(4); roi(1) roi(4)];
    for i = 1:4
        out = dibujarLinea(out, esq(i,:), esq(mod(i,4)+1,:), uint8([0 255 255]));
    end
else
    out = dibujarLinea(out, [1 1], [w 1], uint8([255 0 0]));
    out = dibujarLinea(out, [w 1], [w h], uint8([255 0 0]));
    out = dibujarLinea(out, [w h], [1 h], uint8([255 0 0]));
    out = dibujarLinea(out, [1 h], [1 1], uint8([255 0 0]));
end
end

%% ===================== DETECCIÓN DE MARCAS =====================
function [ok, P, roi, ref, nCand, difPct] = detectarMarcas(img, fOscuro, fAnillo, ...
    areaMarcaPx, margenROI, distX, distY)
% No depende de umbrales fijos: todo es relativo al brillo de la propia foto, así
% funciona igual si la cámara entrega la imagen más clara o más oscura.
ok = false;  P = zeros(4, 2);  roi = [1 1 1 1];  difPct = 0;
[alto, ancho, ~] = size(img);
gris = rgb2gray(img);

% 1. Brillo de referencia = percentil 95 (el papel es lo claro y grande de la escena)
cnt  = imhist(gris);
acum = cumsum(cnt) / numel(gris);
ref  = 255;
for i = 1:256
    if acum(i) >= 0.95, ref = i - 1; break; end
end

% 2. Manchas oscuras (relativas a la referencia)
[L, n] = bwlabel(gris < fOscuro * ref);
props = regionprops(L, 'Area', 'Centroid', 'BoundingBox', 'Extent');   % Solidity no es compatible con codegen

% 3. Candidatas: tamaño y forma de marca + rodeadas de papel claro (anillo)
cc = zeros(n, 2);  bb = zeros(n, 4);  nCand = 0;
e = 6;                                              % px de anillo alrededor de la caja
for k = 1:n
    a = props(k).Area;  b = props(k).BoundingBox;
    rel = b(3) / b(4);
    if a < areaMarcaPx(1) || a > areaMarcaPx(2) || rel <= 0.6 || rel >= 1.4 || props(k).Extent <= 0.65
        continue
    end
    c0 = max(1, round(b(1) + 0.5) - e);   c1 = min(ancho, round(b(1) + b(3) - 0.5) + e);
    r0 = max(1, round(b(2) + 0.5) - e);   r1 = min(alto,  round(b(2) + b(4) - 0.5) + e);
    sA = 0;  nA = 0;  sM = 0;  nM = 0;
    for x = c0:c1
        for y = r0:r1
            v = double(gris(y, x));
            if L(y, x) == k
                sM = sM + v;  nM = nM + 1;
            else
                sA = sA + v;  nA = nA + 1;
            end
        end
    end
    anillo = sA / max(nA, 1);  dentro = sM / max(nM, 1);
    if anillo > fAnillo * ref && dentro < 0.5 * anillo
        nCand = nCand + 1;
        cc(nCand, :) = props(k).Centroid;
        bb(nCand, :) = b;
    end
end
if nCand < 4, return; end

% 4. Elegir 4 candidatas que formen el rectángulo esperado (si hay más de 4, la mejor
%    combinación por proporción X/Y). Esquinas: SI, SD, ID, II.
mejor = inf;  idM = [1 2 3 4];
for i1 = 1:nCand-3
    for i2 = i1+1:nCand-2
        for i3 = i2+1:nCand-1
            for i4 = i3+1:nCand
                c4 = [i1 i2 i3 i4];
                q = cc(c4, :);
                s = q(:,1) + q(:,2);  d = q(:,1) - q(:,2);
                [~, a1] = min(s);  [~, a2] = max(d);  [~, a3] = max(s);  [~, a4] = min(d);
                if a1 == a2 || a1 == a3 || a1 == a4 || a2 == a3 || a2 == a4 || a3 == a4
                    continue
                end
                Q = q([a1 a2 a3 a4], :);
                dp = difEscala(Q, distX, distY);
                if dp < mejor
                    mejor = dp;  idM = c4([a1 a2 a3 a4]);
                end
            end
        end
    end
end
if isinf(mejor), return; end
P = cc(idM, :);
difPct = mejor;

% 5. ROI: caja que encierra las 4 marcas + margen
b4 = bb(idM, :);
roi = [max(1,     floor(min(b4(:,1)))           - margenROI), ...
       max(1,     floor(min(b4(:,2)))           - margenROI), ...
       min(ancho, ceil(max(b4(:,1) + b4(:,3)))  + margenROI), ...
       min(alto,  ceil(max(b4(:,2) + b4(:,4)))  + margenROI)];
ok = true;
end

function dp = difEscala(P, distX, distY)
% Diferencia [%] entre escala X y Y (mm/px). Rectángulo bien visto = ~0-3 %
escX = distX / ((hypot(P(2,1)-P(1,1), P(2,2)-P(1,2)) + hypot(P(3,1)-P(4,1), P(3,2)-P(4,2))) / 2);
escY = distY / ((hypot(P(4,1)-P(1,1), P(4,2)-P(1,2)) + hypot(P(3,1)-P(2,1), P(3,2)-P(2,2))) / 2);
dp = 100 * abs(escX - escY) / ((escX + escY) / 2);
end

%% ===================== AUXILIARES (compatibles con codegen) =====================
function Hm = homografia(s, d)
% Homografía exacta con 4 puntos (sistema lineal 8x8): s = píxel, d = mm
A = zeros(8, 8);  bv = zeros(8, 1);
for i = 1:4
    x = s(i,1);  y = s(i,2);  u = d(i,1);  v = d(i,2);
    A(2*i-1, :) = [x y 1 0 0 0 -u*x -u*y];
    A(2*i,   :) = [0 0 0 x y 1 -v*x -v*y];
    bv(2*i-1) = u;  bv(2*i) = v;
end
h = A \ bv;
Hm = [h(1) h(2) h(3); h(4) h(5) h(6); h(7) h(8) 1];
end

function guardarPPM(ruta, img)
% Imagen RGB sin compresión (se abre con el visor de imágenes de la Pi)
fid = fopen(ruta, 'w');
if fid < 0, return; end
fprintf(fid, 'P6\n%d %d\n255\n', int32(size(img, 2)), int32(size(img, 1)));
fwrite(fid, permute(img, [3 2 1]), 'uint8');
fclose(fid);
end

function renombrar(origen, destino)
if coder.target('MATLAB')
    movefile(origen, destino, 'f');
else
    coder.cinclude('stdio.h');
    coder.ceval('rename', [origen char(0)], [destino char(0)]);
end
end

function salir(codigo)
% Termina el .elf con un código de salida (0 = OK) para que quien lo llame sepa cómo terminó
if ~coder.target('MATLAB')
    coder.cinclude('stdlib.h');
    coder.ceval('exit', codigo);
end
end

function img = dibujarCruz(img, cx, cy, col)
[h, w, ~] = size(img);
x = round(cx);  y = round(cy);
if x < 1 || x > w || y < 1 || y > h, return; end
r1 = max(1, y-12);  r2 = min(h, y+12);
c1 = max(1, x-12);  c2 = min(w, x+12);
for ch = 1:3
    img(r1:r2, max(1,x-1):min(w,x+1), ch) = col(ch);
    img(max(1,y-1):min(h,y+1), c1:c2, ch) = col(ch);
end
end

function img = dibujarLinea(img, p, q, col)
[h, w, ~] = size(img);
n = ceil(max(abs(q(1) - p(1)), abs(q(2) - p(2)))) + 1;
for t = 0:n
    x = round(p(1) + (q(1) - p(1)) * t / n);
    y = round(p(2) + (q(2) - p(2)) * t / n);
    for dy = -1:1
        for dx = -1:1
            xx = x + dx;  yy = y + dy;
            if xx >= 1 && xx <= w && yy >= 1 && yy <= h
                img(yy, xx, :) = reshape(col, 1, 1, 3);
            end
        end
    end
end
end