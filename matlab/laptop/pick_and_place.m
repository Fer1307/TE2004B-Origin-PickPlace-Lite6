% ============================================================================
%  pick_and_place.m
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
%  Pick and place completo desde la laptop (etapa 1, versión final).
%    1) Robot a HOME para no tapar la cámara.
%    2) Una foto con exposición y balance de blancos fijos -> marcas -> homografía.
%    3) Recorte al área de las marcas; todo lo demás se procesa solo ahí.
%    4) Clasificación de color en una pasada y un etiquetado que respeta el color:
%       huecos dentro de la charola, piezas fuera.
%    5) Pose de la charola (ajuste rígido de Kabsch), ángulo de cada figura
%       (armónico de simetría k) y del poste de agarre (Sobel local).
%    6) Paralaje, mm -> robot, orden por ramificación y poda y ejecución.
%
%  Marco del área: origen en la esquina exterior superior izquierda, X hacia P2,
%  Y hacia P4 (hacia abajo en la imagen). Los ángulos se calculan en el marco
%  derecho (x, -y), el mismo de los STL.
%
%  Complejidad (N = píxeles del recorte, n = piezas <= 7):
%    visión  O(N) en tiempo y memoria (uint8/logical; HSV en single solo del recorte)
%    orden   ramificación y poda: peor caso O(n!), en la práctica ~250 nodos; memoria O(n)
%
%  Corre en: MATLAB (laptop) con el robot por Ethernet y la cámara en la Pi.
%  Necesita: calibracion_robot.mat (robot_calibration.m) y la contraseña de la Pi:
%            setenv('PI_PASS', 'contraseña') antes de correr.
% ============================================================================
clc; clear; close all;

%% 0. PARÁMETROS
% ---------- Raspberry Pi ----------
piIP   = '10.50.126.210';
piUser = 'origin_labs';
piPass = getenv('PI_PASS');       % se define con setenv('PI_PASS', ...) para no escribirla aquí

% ---------- Robot ----------
ipRobot    = '192.168.1.171';
offsetX    = 9;   offsetY = 9;     % mm: borde exterior -> centro de P1 (los de robot_calibration.m)
Zagarre    = 90;                   % mm, Z del robot al cerrar la pinza sobre el poste
Zsoltar    = Zagarre + 17;         % mm, Z al soltar sobre el hueco (la pieza cae unos mm)
Zsegura    = 150;                  % mm, traslados: la pieza cargada debe librar las demás (20 mm de alto)
roll = 180;  pitch = 0;
alcanceMax = 415;                  % mm, radio máximo en XY; lo que quede más lejos se omite

% ---------- Trim fino (mm, marco del robot; +X = izquierda en la imagen) ----------
trimPick  = [-1 0];
trimPlace = [0 0];

% ---------- Yaw de la pinza ----------
signoYaw  = 1;                     % +1 o -1: sentido del yaw del robot con roll = 180
offsetYaw = 0;                     % grados, si con yaw = 0 las mordazas no quedan alineadas a X/Y

% ---------- Velocidades ----------
vXY = 300;  aXY = 2000;            % traslados [mm/s, mm/s^2]
vZ  = 120;  aZ  = 1000;            % subir y bajar [mm/s, mm/s^2]
radioBlend = 0;                    % mm, sin blending: con blending y cambio de yaw el controlador da error C21
vJ = 40;  aJ = 300;                % HOME: velocidad articular [°/s, °/s^2]
esperarCadaMov = true;             % cada movimiento termina antes de mandar el siguiente
tPinza     = 0.8;                  % s que se espera a que la pinza abra o cierre

% ---------- Planificación ----------
radioLibre = 30;                   % mm: no soltar encima de una pieza aún no recogida

% ---------- Paralaje ----------
corregirParalaje = true;
Hcam   = 630;                      % mm, mesa -> cámara
hPieza = 10;                       % mm, altura del contorno visible (la base de la pieza)
hHueco = 4;                        % mm: piso pintado del hueco (z = 4)

% ---------- Cámara (iguales que en la Pi: todas las fotos salen igual) ----------
cam.res        = [1600 1200];
cam.exposicion = 300;              % 0.1 ms (0 = automática)
cam.tempBlanco = 4500;             % K (0 = automático)
cam.nDescartar = 8;

% ---------- Visión (umbrales relativos al brillo de referencia de la foto) ----------
vis.res          = cam.res;
vis.distX        = 232;   vis.distY = 282;   vis.ladoMarca = 18;
vis.fOscuro      = 0.45;           % marcas y charola: gris < fOscuro * referencia
vis.fAnillo      = 0.75;           % alrededor de una marca debe haber papel claro
vis.areaMarcaPx  = [500 2600];     % px a 1600x1200 (una marca de 18 mm mide ~1200 px)
vis.margenROI    = 5;              % px alrededor de las marcas
vis.margenArea   = 3;              % mm que se recortan hacia adentro del área (evita la cinta)
vis.vObjetivo    = 215;            % el brillo se normaliza a este valor antes de HSV
vis.radioAgarre  = 7;              % mm: ventana alrededor del centro para ver el poste 10x10
vis.tolArea      = 0.50;
vis.hsv = [ ...                    % [Hmin Hmax Smin Smax Vmin Vmax], medidos con la cámara fija
    0.330 0.500  0.35 1.00  0.15 0.95; ... % 1: Verde    -> Rectangulo
    0.000 0.033  0.60 1.00  0.25 1.00; ... % 2: Rojo     -> Cruz
    0.640 0.810  0.16 0.85  0.30 0.95; ... % 3: Morado   -> Pentagono
    0.850 0.9999 0.30 1.00  0.35 1.00; ... % 4: Rosa     -> Cuadrado
    0.101 0.210  0.35 1.00  0.40 1.00; ... % 5: Amarillo -> Triangulo
    0.510 0.635  0.40 1.00  0.30 1.00; ... % 6: Azul     -> Estrella
    0.034 0.100  0.50 1.00  0.35 1.00];    % 7: Naranja  -> Circulo
vis.areaSTL     = [720 720 859 784 499 540 1018];   % mm2, huella de la pieza
vis.areaHueco   = [800 810 900 850 580 565 1065];   % mm2, piso pintado visto desde arriba (medido)
vis.areaCharola = 110 * 210;                        % mm2
vis.tolCharola  = 0.40;
vis.nombres    = {'Rectangulo','Cruz','Pentagono','Cuadrado','Triangulo','Estrella','Circulo'};

% ---------- Geometría de los STL ----------
simK   = [2 4 5 4 3 5 Inf];
argRef = [0 0 -90 180 90 -90 NaN];        % grados, fase del armónico k de cada figura en su STL
huecoModelo = [-27 -25; -27 25; -27 75; 27 -75; 27 -25; 27 25; 27 75];
vis.simK = simK;  vis.argRef = argRef;

%% 1. Robot: conectar y mandar a HOME
if isempty(piPass) || strcmp(piPass, 'TU_PASSWORD')
    error('Falta la contraseña de la Pi: corre setenv(''PI_PASS'', ''tu_contraseña'') antes.');
end
if ~isfile('calibracion_robot.mat')
    error('No se encuentra calibracion_robot.mat en la carpeta actual.');
end
load('calibracion_robot.mat', 'T');

xarm = py.importlib.import_module('xarm.wrapper');
arm  = xarm.XArmAPI(ipRobot);
cleanupObj = onCleanup(@() cerrarConexion(arm));
if ~logical(arm.connected)
    error('No se pudo conectar con el robot.');
end
arm.clean_error();  arm.clean_warn();  pause(0.5);
if int64(arm.motion_enable(pyargs('enable', true))) ~= 0 || ...
   int64(arm.set_mode(int32(0))) ~= 0 || int64(arm.set_state(int32(0))) ~= 0
    error('Error al habilitar el robot.');
end
pause(0.5);

p0 = posActual(arm);
if p0(3) < Zsegura
    moverL(arm, [p0(1:2) Zsegura], [roll pitch p0(6)], vZ, aZ, 0, true);
end
irHome(arm, vJ, aJ);
pinza(arm, false, 0.8);
pinza(arm, true,  0.8);
disp('Pinza lista (abierta).');

%% 2. Foto + escena
img = capturar(cam, piIP, piUser, piPass);
tic;
esc = detectarEscena(img, vis);
fprintf('Visión: %.2f s (recorte %dx%d px = %.0f %% de la imagen)\n', toc, ...
    esc.roi(3)-esc.roi(1)+1, esc.roi(4)-esc.roi(2)+1, ...
    100*(esc.roi(3)-esc.roi(1)+1)*(esc.roi(4)-esc.roi(2)+1)/prod(vis.res));
piezas = esc.piezas;  huecos = esc.huecos;  tform = esc.tform;
if isempty(piezas), error('No se detectó ninguna pieza fuera de la charola.'); end

%% 3. Paralaje
[cx, cy] = transformPointsForward(tform, vis.res(1)/2, vis.res(2)/2);   % nadir ~ centro de imagen
nadir = [cx cy];
corr = @(xy, h) xy;
if corregirParalaje
    corr = @(xy, h) nadir + (xy - nadir) * (1 - h/Hcam);
end
for i = 1:numel(piezas)
    xy = corr([piezas(i).x_mm piezas(i).y_mm], hPieza);
    piezas(i).x_mm = xy(1);  piezas(i).y_mm = xy(2);
end

%% 4. Pose de la charola (ajuste rígido modelo -> huecos detectados, marco derecho)
if isempty(huecos), error('No se detectó ningún hueco de color en la charola.'); end
idsH = [huecos.id]';
Dh   = corr([[huecos.x_mm]' [huecos.y_mm]'], hHueco);
Dh   = [Dh(:,1) -Dh(:,2)];
Mh   = huecoModelo(idsH, :);
if numel(idsH) < 2
    cB = corr(esc.charolaCentro_mm, hHueco);
    Dh = [Dh; cB(1) -cB(2)];  Mh = [Mh; 0 0];
    warning('Solo 1 hueco detectado: la pose de la charola usa también su centroide (menos precisa).');
end
[Rb, tb] = ajusteRigido(Mh, Dh);
thCharola = atan2d(Rb(2,1), Rb(1,1));
predRH = (Rb * huecoModelo' + tb)';
predHueco = [predRH(:,1) -predRH(:,2)];

res = hypot(Dh(1:numel(idsH),1) - predRH(idsH,1), Dh(1:numel(idsH),2) - predRH(idsH,2));
fprintf('\n=== CHAROLA ===\nÁngulo %.1f° | huecos usados %d/7 | residuo máx %.1f mm\n', ...
    thCharola, numel(idsH), max(res));
if max(res) > 5
    warning('Un hueco quedó a más de 5 mm del modelo: revisa colores o la máscara de la charola.');
end

%% 5. Ángulos, yaw y coordenadas del robot
n = numel(piezas);
pickR = zeros(n,2); placeR = zeros(n,2); yawPick = zeros(n,1); yawPlace = zeros(n,1);
for i = 1:n
    id = piezas(i).id;
    pk = [piezas(i).x_mm piezas(i).y_mm];
    pl = predHueco(id, :);
    [pickR(i,1),  pickR(i,2)]  = transformPointsForward(T, pk(1) - offsetX, pk(2) - offsetY);
    [placeR(i,1), placeR(i,2)] = transformPointsForward(T, pl(1) - offsetX, pl(2) - offsetY);
    pickR(i,:)  = pickR(i,:)  + trimPick;
    placeR(i,:) = placeR(i,:) + trimPlace;

    aAgarre    = anguloRobot(T, pk, piezas(i).thetaAgarre, offsetX, offsetY);
    yawPick(i) = wrapPer(signoYaw * aAgarre + offsetYaw, 90);
    if isinf(simK(id))
        delta = 0;
    else
        aPieza = anguloRobot(T, pk, piezas(i).theta, offsetX, offsetY);
        aHueco = anguloRobot(T, pl, thCharola,       offsetX, offsetY);
        delta  = wrapPer(aHueco - aPieza, 360 / simK(id));
    end
    yawPlace(i) = yawPick(i) + signoYaw * delta;
    piezas(i).delta = delta;
end

ok = hypot(pickR(:,1), pickR(:,2)) <= alcanceMax & hypot(placeR(:,1), placeR(:,2)) <= alcanceMax;
for i = find(~ok)'
    fprintf('[OMITIDA] %s fuera de alcance (>%d mm).\n', piezas(i).Forma, alcanceMax);
end
piezas = piezas(ok); pickR = pickR(ok,:); placeR = placeR(ok,:);
yawPick = yawPick(ok); yawPlace = yawPlace(ok);
n = numel(piezas);
if n == 0, error('Ninguna pieza dentro de alcance.'); end

%% 6. Orden óptimo: ramificación y poda
pH = posActual(arm);
inicio = pH(1:2);
[orden, tOpt, nodos, tOrig] = ordenPoda(pickR, placeR, inicio, radioLibre, vXY, aXY);
if isinf(tOpt), error('No hay orden válido (destinos bloqueados).'); end

tFijo = n * (2*tMov(Zsegura - Zagarre, vZ, aZ) + 2*tMov(Zsegura - Zsoltar, vZ, aZ) + 2*tPinza);
fprintf('\n=== PLAN (%d piezas) ===  nodos explorados: %d (fuerza bruta: %d permutaciones)\n', ...
    n, nodos, factorial(n));
fprintf('%-3s %-11s %8s %8s %8s %18s %18s\n', '#', 'Pieza', 'θ pieza', 'giro', 'yaw', 'Robot pick', 'Robot place');
for k = 1:n
    i = orden(k);
    fprintf('%-3d %-11s %7.1f° %7.1f° %7.1f° (%6.1f, %6.1f)  (%6.1f, %6.1f)\n', k, piezas(i).Forma, ...
        piezas(i).theta, piezas(i).delta, yawPick(i), pickR(i,1), pickR(i,2), placeR(i,1), placeR(i,2));
end
if ~isinf(tOrig)
    fprintf('Traslados: %.1f s óptimo vs %.1f s en orden fijo (ahorro %.0f %%)\n', ...
        tOpt, tOrig, 100*(tOrig - tOpt)/tOrig);
end
fprintf('Tiempo total estimado: %.1f s\n', tOpt + tFijo);

%% 7. Figura
figure('Name', 'Plan pick & place'); imshow(img); hold on;
r = esc.roi;
rectangle('Position', [r(1) r(2) r(3)-r(1) r(4)-r(2)], 'EdgeColor', 'c', 'LineStyle', '--');
plot(esc.P(:,1), esc.P(:,2), 'g+', 'MarkerSize', 12, 'LineWidth', 2);
B = bwboundaries(esc.charolaMask, 'noholes');
plot(B{1}(:,2) + r(1) - 1, B{1}(:,1) + r(2) - 1, 'w-', 'LineWidth', 1.5);
[hx, hy] = transformPointsInverse(tform, predHueco(:,1), predHueco(:,2));
plot(hx, hy, 'mo', 'MarkerSize', 12, 'LineWidth', 2);
for k = 1:n
    i = orden(k);
    Bc = piezas(i).contorno_px;
    plot(Bc(:,2), Bc(:,1), 'y-', 'LineWidth', 2);
    [pxI, pyI] = transformPointsInverse(tform, piezas(i).x_mm, piezas(i).y_mm);   % 'py' taparía la interfaz de Python
    d = 15 * [cosd(piezas(i).theta), -sind(piezas(i).theta)];
    [qx, qy] = transformPointsInverse(tform, piezas(i).x_mm + d(1), piezas(i).y_mm + d(2));
    plot([pxI qx], [pyI qy], 'r-', 'LineWidth', 2);
    dA = 10 * [cosd(piezas(i).thetaAgarre), -sind(piezas(i).thetaAgarre)];
    [ax2, ay2] = transformPointsInverse(tform, piezas(i).x_mm + dA(1), piezas(i).y_mm + dA(2));
    plot([pxI ax2], [pyI ay2], 'c-', 'LineWidth', 2);
    id = piezas(i).id;
    plot([pxI hx(id)], [pyI hy(id)], 'm--', 'LineWidth', 1);
    text(pxI + 14, pyI, sprintf('%d: %s', k, piezas(i).Forma), ...
        'Color', 'k', 'BackgroundColor', 'w', 'FontSize', 9, 'FontWeight', 'bold');
end
title(sprintf('Charola %.1f° | %d piezas | ~%.0f s', thCharola, n, tOpt + tFijo));
hold off; drawnow;

input('Revisa la figura. ENTER para ejecutar, Ctrl+C para cancelar: ', 's');

%% 8. Ejecución
for k = 1:n
    i  = orden(k);
    pk = pickR(i,:);  pl = placeR(i,:);
    rP = [roll pitch yawPick(i)];  rD = [roll pitch yawPlace(i)];
    fprintf('[%d/%d] %-10s yaw %.1f° -> %.1f°\n', k, n, piezas(i).Forma, yawPick(i), yawPlace(i));
    w = esperarCadaMov;
    moverL(arm, [pk Zsegura], rP, vXY, aXY, radioBlend, w);
    moverL(arm, [pk Zagarre], rP, vZ,  aZ,  0,          true);
    pinza(arm, false, tPinza);
    moverL(arm, [pk Zsegura], rP, vZ,  aZ,  radioBlend, w);
    moverL(arm, [pl Zsegura], rD, vXY, aXY, radioBlend, w);
    moverL(arm, [pl Zsoltar], rD, vZ,  aZ,  0,          true);
    pinza(arm, true, tPinza);
end
moverL(arm, [pl Zsegura], rD, vZ, aZ, 0, true);
irHome(arm, vJ, aJ);

errFinal = cell(arm.get_err_warn_code());
if int64(errFinal{2}{1}) ~= 0
    error('El controlador reportó código %d al finalizar.', int64(errFinal{2}{1}));
end
fprintf('Listo: %d piezas en la charola.\n', n);

%% ======================= FUNCIONES =======================

function img = capturar(cam, ip, usuario, pass)
% Fija exposición y balance de blancos (como el .elf) para que los umbrales HSV valgan igual
for intento = 1:3
    try
        r = raspi(ip, usuario, pass);
        w = webcam(r, 1, sprintf('%dx%d', cam.res(1), cam.res(2)));
        img = snapshot(w);                            %#ok<NASGU> abre el flujo
        if cam.exposicion > 0
            system(r, sprintf('v4l2-ctl -d /dev/video0 -c auto_exposure=1 -c exposure_time_absolute=%d', cam.exposicion));
        end
        if cam.tempBlanco > 0
            system(r, sprintf('v4l2-ctl -d /dev/video0 -c white_balance_automatic=0 -c white_balance_temperature=%d', cam.tempBlanco));
        end
        for k = 1:cam.nDescartar
            img = snapshot(w);
        end
        clear w r
        imwrite(img, 'captura_pick_place.png');
        return
    catch err
        fprintf('  Falló la captura (intento %d/3): %s\n', intento, err.message);
        clear w r
        pause(3);
    end
end
error('No se pudo capturar de la cámara tras 3 intentos.');
end

function esc = detectarEscena(img, vis)
gris = im2gray(img);

% --- 1) Brillo de referencia (percentil 95, O(N) con histograma) ---
ref = percentil(gris, 0.95);

% --- 2) Marcas -> homografía y recorte ---
[P, roi] = detectarMarcas(gris, ref, vis);
c = vis.ladoMarca / 2;
puntosReales = [c c; c+vis.distX c; c+vis.distX c+vis.distY; c c+vis.distY];
tform = fitgeotform2d(P, puntosReales, 'projective');
x0 = roi(1);  y0 = roi(2);
rec  = img(roi(2):roi(4), roi(1):roi(3), :);
gRec = gris(roi(2):roi(4), roi(1):roi(3));
toMM = @(x, y) deal_xy(tform, x + x0 - 1, y + y0 - 1);         % píxel del recorte -> mm
anchoA = vis.distX + vis.ladoMarca;  altoA = vis.distY + vis.ladoMarca;

% --- 3) Charola: mancha oscura de ~110x210 mm ---
[Lc, nc] = bwlabel(gRec < vis.fOscuro * ref);
pc = regionprops(Lc, 'Area', 'Centroid');
kC = 0;  eMin = inf;
for k = 1:nc
    [xm, ym] = toMM(pc(k).Centroid(1), pc(k).Centroid(2));
    aMM = pc(k).Area * mm2PorPx(tform, pc(k).Centroid + [x0 y0] - 1);
    e = abs(aMM - vis.areaCharola) / vis.areaCharola;
    if e < vis.tolCharola && e < eMin && xm > 0 && xm < anchoA && ym > 0 && ym < altoA
        kC = k;  eMin = e;
    end
end
if kC == 0
    error('No se encontró la charola (mancha negra de ~%d mm2).', vis.areaCharola);
end
charolaMask = imfill(Lc == kC, 'holes');
[tcx, tcy, tth] = poseRectCharola(charolaMask);                % centro y eje largo (px del recorte)
[xc, yc] = toMM(pc(kC).Centroid(1), pc(kC).Centroid(2));

% --- 4) Clasificación de color en UNA pasada (solo el recorte) ---
C = clasificar(rec, vis.hsv, vis.vObjetivo / max(ref, 1));

% --- 5) UN etiquetado (unión de conjuntos) que respeta el color: piezas y huecos ---
%      piezas de distinto color que se tocan quedan separadas
[L, n] = etiquetarPorColor(C, 0.35, 50);
props = regionprops(L, 'Area', 'Centroid', 'BoundingBox', 'Solidity', ...
    'MajorAxisLength', 'MinorAxisLength', 'PixelIdxList');

piezas = struct('id', {}, 'Forma', {}, 'x_mm', {}, 'y_mm', {}, 'theta', {}, 'thetaAgarre', {}, ...
                'calidadAgarre', {}, 'delta', {}, 'area_mm2', {}, 'contorno_px', {});
huecos = struct('id', {}, 'x_mm', {}, 'y_mm', {}, 'area_mm2', {});
mejorP = zeros(7, 1);  scP = -inf(7, 1);  mejorH = zeros(7, 1);  eH = inf(7, 1);
m = vis.margenArea;
for k = 1:n
    cpx = props(k).Centroid;
    [xm, ym] = toMM(cpx(1), cpx(2));
    if xm < m || xm > anchoA - m || ym < m || ym > altoA - m, continue; end
    v = C(props(k).PixelIdxList);  v = v(v > 0);
    if isempty(v), continue; end
    cl = mode(double(v));                                         % color por mayoría
    cl = rojoNaranjaPorForma(cl, props(k).Solidity);              % cruz vs círculo por su forma
    aMM = props(k).Area * mm2PorPx(tform, cpx + [x0 y0] - 1);
    if dentroCharola(toMM, cpx, tcx, tcy, tth)                    % hueco (forma conocida, no silueta)
        e = abs(aMM - vis.areaHueco(cl)) / vis.areaHueco(cl);
        if e < vis.tolArea && e < eH(cl), eH(cl) = e;  mejorH(cl) = k; end
    else                                                          % pieza
        e = abs(aMM - vis.areaSTL(cl)) / vis.areaSTL(cl);
        if e < vis.tolArea && validarGeometria(cl, props(k)) && -e > scP(cl)
            scP(cl) = -e;  mejorP(cl) = k;
        end
    end
end

fprintf('\n=== DETECCIÓN ===  (referencia de brillo %d)\n', ref);
for cl = 1:7
    if mejorH(cl) > 0
        k = mejorH(cl);
        [hxm, hym] = toMM(props(k).Centroid(1), props(k).Centroid(2));
        huecos(end+1) = struct('id', cl, 'x_mm', hxm, 'y_mm', hym, 'area_mm2', ...
            props(k).Area * mm2PorPx(tform, props(k).Centroid + [x0 y0] - 1)); %#ok<AGROW>
    end
    if mejorP(cl) == 0
        fprintf('[FALTA] %-10s pieza | hueco %s\n', vis.nombres{cl}, siNo(mejorH(cl) > 0));
        continue
    end
    k = mejorP(cl);  cpx = props(k).Centroid;  bb = props(k).BoundingBox;
    [xm, ym] = toMM(cpx(1), cpx(2));

    % Contorno solo de la ventana de la pieza (no de toda la imagen)
    c0 = floor(bb(1)) + 1;  r0 = floor(bb(2)) + 1;
    sub = L(r0:r0+bb(4)-1, c0:c0+bb(3)-1) == k;
    Bp = bwboundaries(sub, 'noholes');  Bp = Bp{1} + [r0 c0] - 1;     % [fila col] en el recorte
    [bx, by] = toMM(Bp(:,2), Bp(:,1));
    th = 0;
    if ~isinf(vis.simK(cl))
        th = orientacionArmonica([bx -by], vis.simK(cl), vis.argRef(cl));
    end

    % Poste de agarre: Sobel solo en el círculo de radioAgarre alrededor del centro
    rPx = vis.radioAgarre / sqrt(mm2PorPx(tform, cpx + [x0 y0] - 1));
    [aPx, calidad] = anguloAgarre(gRec, L, k, cpx, rPx);
    [ux, uy] = toMM(cpx(1) + 10*cosd(aPx), cpx(2) + 10*sind(aPx));
    thAg = atan2d(-(uy - ym), ux - xm);
    if calidad < 0.25
        warning('%s: agarre poco visible (calidad %.2f); se usa la silueta.', vis.nombres{cl}, calidad);
        thAg = th;
    end
    piezas(end+1) = struct('id', cl, 'Forma', vis.nombres{cl}, 'x_mm', xm, 'y_mm', ym, ...
        'theta', th, 'thetaAgarre', thAg, 'calidadAgarre', calidad, 'delta', 0, ...
        'area_mm2', props(k).Area * mm2PorPx(tform, cpx + [x0 y0] - 1), ...
        'contorno_px', Bp + [y0 x0] - 1); %#ok<AGROW>                % a la imagen completa
    fprintf('[ OK  ] %-10s (%6.1f, %6.1f) mm | θ = %6.1f° | agarre %6.1f° (calidad %.2f) | hueco %s\n', ...
        vis.nombres{cl}, xm, ym, th, wrapPer(thAg, 90), calidad, siNo(mejorH(cl) > 0));
end

esc = struct('piezas', piezas, 'huecos', huecos, 'tform', tform, 'P', P, 'roi', roi, ...
             'charolaMask', charolaMask, 'charolaCentro_mm', [xc yc]);
end

function [P, roi] = detectarMarcas(gris, ref, vis)
% Manchas oscuras relativas a la referencia, con tamaño/forma de marca y rodeadas de papel claro
[alto, ancho] = size(gris);
[L, ~] = bwlabel(gris < vis.fOscuro * ref);
pr = regionprops(L, 'Area', 'Centroid', 'BoundingBox', 'Extent');
cc = zeros(0, 2);  bb = zeros(0, 4);  e = 6;
for k = 1:numel(pr)
    b = pr(k).BoundingBox;  rel = b(3) / b(4);
    if pr(k).Area < vis.areaMarcaPx(1) || pr(k).Area > vis.areaMarcaPx(2) || ...
       rel <= 0.6 || rel >= 1.4 || pr(k).Extent <= 0.65
        continue
    end
    c0 = max(1, round(b(1)+0.5)-e);  c1 = min(ancho, round(b(1)+b(3)-0.5)+e);
    r0 = max(1, round(b(2)+0.5)-e);  r1 = min(alto,  round(b(2)+b(4)-0.5)+e);
    win = double(gris(r0:r1, c0:c1));  enM = L(r0:r1, c0:c1) == k;
    anillo = mean(win(~enM));  dentro = mean(win(enM));
    if anillo > vis.fAnillo * ref && dentro < 0.5 * anillo
        cc(end+1, :) = pr(k).Centroid;  bb(end+1, :) = b; %#ok<AGROW>
    end
end
if size(cc, 1) < 4
    error('Solo %d marcas candidatas: revisa iluminación o que nada tape una marca.', size(cc,1));
end
% Si hay más de 4, la combinación que mejor forma el rectángulo de distX x distY
combos = nchoosek(1:size(cc,1), 4);  mejor = inf;  id = [];
for q = 1:size(combos, 1)
    Q = cc(combos(q,:), :);
    s = Q(:,1) + Q(:,2);  d = Q(:,1) - Q(:,2);
    [~, a1] = min(s); [~, a2] = max(d); [~, a3] = max(s); [~, a4] = min(d);
    if numel(unique([a1 a2 a3 a4])) < 4, continue; end
    o = combos(q, [a1 a2 a3 a4]);
    dp = difEscala(cc(o,:), vis.distX, vis.distY);
    if dp < mejor, mejor = dp;  id = o; end
end
if isempty(id), error('Las marcas no forman un rectángulo.'); end
P = cc(id, :);
b4 = bb(id, :);  mR = vis.margenROI;
roi = [max(1, floor(min(b4(:,1))) - mR), max(1, floor(min(b4(:,2))) - mR), ...
       min(ancho, ceil(max(b4(:,1) + b4(:,3))) + mR), min(alto, ceil(max(b4(:,2) + b4(:,4))) + mR)];
end

function dp = difEscala(P, distX, distY)
escX = distX / ((hypot(P(2,1)-P(1,1), P(2,2)-P(1,2)) + hypot(P(3,1)-P(4,1), P(3,2)-P(4,2))) / 2);
escY = distY / ((hypot(P(4,1)-P(1,1), P(4,2)-P(1,2)) + hypot(P(3,1)-P(2,1), P(3,2)-P(2,2))) / 2);
dp = 100 * abs(escX - escY) / ((escX + escY) / 2);
end

function C = clasificar(rec, T, kV)
% Una pasada vectorizada sobre el recorte: 0 = nada, 1..7 = color. HSV en single (no double).
X  = single(rec);
mx = max(X, [], 3);  mn = min(X, [], 3);  d = mx - mn;
R = X(:,:,1);  G = X(:,:,2);  Bc = X(:,:,3);
dd = max(d, eps('single'));
H = zeros(size(mx), 'single');
iR = mx == R;  iG = ~iR & mx == G;  iB = ~iR & ~iG;
H(iR) = mod((G(iR) - Bc(iR)) ./ dd(iR), 6);
H(iG) = (Bc(iG) - R(iG)) ./ dd(iG) + 2;
H(iB) = (R(iB) - G(iB)) ./ dd(iB) + 4;
H = H / 6;
S = d ./ max(mx, 1);
V = min(1, mx * kV / 255);
C = zeros(size(mx), 'uint8');
valido = d > 0;
for c = 7:-1:1                                   % rangos de tono disjuntos: el orden no importa
    t = T(c, :);
    if t(1) <= t(2), okH = H >= t(1) & H <= t(2);
    else,            okH = H >= t(1) | H <= t(2);
    end
    C(valido & okH & S >= t(3) & S <= t(4) & V >= t(5) & V <= t(6)) = c;
end
end

function [L, n] = etiquetarPorColor(C, frac, minArea)
% Etiquetado de componentes que RESPETA EL COLOR: dos píxeles a <= 3 px solo se unen si
% tienen la misma clase. Así dos piezas de distinto color que se tocan nunca
% quedan en la misma mancha. Una sola pasada con unión de conjuntos (union-find), O(N).
% Después: (1) cada mancha chica se absorbe en su vecina más grande si mide menos de
% frac * vecina (bordes y marcas de otro tono dentro de una pieza); (2) se descartan las
% de menos de minArea px; (3) se rellenan los huecos de cada objeto dentro de su caja.
% La búsqueda de raíz va en línea (sin llamar a otra función) para no copiar el arreglo
% de padres en cada llamada (~3 MB): en el .elf eso lo hacía tardar minutos.
R = 3;                                           % px: alcance de unión dentro del mismo color
% Grupo de cada color para unir: rojo (2) y naranja (7) cuentan como uno solo, porque las
% caras oscuras de la cruz caen entre los dos tonos y la partían. La mayoría de votos
% (statsComp / mode) decide después si la mancha es roja o naranja.
grp = uint8([1 2 3 4 5 6 2]);
[h, w] = size(C);
L   = zeros(h, w, 'int32');
par = zeros(1, h*w, 'int32');
nl  = int32(0);
% ---- 1) primera pasada: etiquetas provisionales + uniones ----
for x = 1:w
    for y = 1:h
        c = C(y, x);
        if c == 0, continue; end
        gc = grp(c);
        lab = int32(0);
        % Vecinos ya visitados del MISMO color hasta a R px: une piezas que una sombra
        % (línea sin color de 1-2 px) parte en dos, sin unir colores distintos.
        for dx = 0:R
            for dy = -R:R
                if dx == 0 && dy >= 0, continue; end      % misma columna: solo las de arriba
                yy = y + dy;  xx = x - dx;
                if yy < 1 || yy > h || xx < 1, continue; end
                cv = C(yy, xx);
                if cv == 0 || grp(cv) ~= gc, continue; end
                q = L(yy, xx);
                if lab == 0
                    lab = q;
                else
                    ra = lab;  while par(ra) ~= ra, par(ra) = par(par(ra));  ra = par(ra); end
                    rb = q;    while par(rb) ~= rb, par(rb) = par(par(rb));  rb = par(rb); end
                    if ra < rb, par(rb) = ra; elseif rb < ra, par(ra) = rb; end
                end
            end
        end
        if lab == 0
            nl = nl + 1;  par(nl) = nl;  lab = nl;
        end
        L(y, x) = lab;
    end
end
% ---- 2) etiquetas compactas 1..n1 y tamaños ----
nuevo = zeros(1, nl, 'int32');  n1 = int32(0);
for i = 1:nl
    r = int32(i);  while par(r) ~= r, par(r) = par(par(r));  r = par(r); end
    if nuevo(r) == 0, n1 = n1 + 1;  nuevo(r) = n1; end
    nuevo(i) = nuevo(r);
end
sz = zeros(1, n1);
for x = 1:w
    for y = 1:h
        if L(y, x) > 0
            L(y, x) = nuevo(L(y, x));
            sz(L(y, x)) = sz(L(y, x)) + 1;
        end
    end
end
% ---- 3) vecina más grande de cada mancha ----
vec = zeros(1, n1, 'int32');
for x = 1:w
    for y = 1:h
        a = L(y, x);
        if a == 0, continue; end
        for t = 1:2
            if t == 1, yy = y + 1;  xx = x; else, yy = y;  xx = x + 1; end
            if yy > h || xx > w, continue; end
            b = L(yy, xx);
            if b == 0 || b == a, continue; end
            if vec(a) == 0 || sz(b) > sz(vec(a)), vec(a) = b; end
            if vec(b) == 0 || sz(a) > sz(vec(b)), vec(b) = a; end
        end
    end
end
% ---- 4) absorber manchas chicas (de la más chica a la más grande) ----
p2 = int32(1:n1);  sz2 = sz;
[~, orden] = sort(sz);
for q = 1:n1
    a = int32(orden(q));
    if vec(a) == 0, continue; end
    ra = a;       while p2(ra) ~= ra, p2(ra) = p2(p2(ra));  ra = p2(ra); end
    rj = vec(a);  while p2(rj) ~= rj, p2(rj) = p2(p2(rj));  rj = p2(rj); end
    if ra ~= rj && sz2(ra) < frac * sz2(rj)
        p2(ra) = rj;  sz2(rj) = sz2(rj) + sz2(ra);  sz2(ra) = 0;
    end
end
% ---- 5) etiquetas finales (solo objetos >= minArea) y su caja ----
fin = zeros(1, n1, 'int32');  nI = int32(0);
for i = 1:n1
    r = int32(i);  while p2(r) ~= r, p2(r) = p2(p2(r));  r = p2(r); end
    if sz2(r) >= minArea
        if fin(r) == 0, nI = nI + 1;  fin(r) = nI; end
        fin(i) = fin(r);
    end
end
n = double(nI);
c0 = inf(1, n);  c1 = zeros(1, n);  r0 = inf(1, n);  r1 = zeros(1, n);
for x = 1:w
    for y = 1:h
        if L(y, x) > 0
            k = fin(L(y, x));
            L(y, x) = k;
            if k > 0
                c0(k) = min(c0(k), x);  c1(k) = max(c1(k), x);
                r0(k) = min(r0(k), y);  r1(k) = max(r1(k), y);
            end
        end
    end
end
% ---- 6) rellenar huecos de cada objeto dentro de su caja ----
for k = 1:n
    sub = L(r0(k):r1(k), c0(k):c1(k)) == k;
    lleno = imfill(sub, 'holes');
    for x = 1:size(sub, 2)
        for y = 1:size(sub, 1)
            if lleno(y, x) && L(r0(k)+y-1, c0(k)+x-1) == 0
                L(r0(k)+y-1, c0(k)+x-1) = k;
            end
        end
    end
end
L = double(L);                                   % regionprops y el resto esperan double
end

function cl = rojoNaranjaPorForma(cl, sol)
% Rojo (cruz) y naranja (círculo) cambian de tono con la luz y se enciman (medido: con más
% luz la cruz llega a H 0.029-0.040, el rango del círculo). La forma no cambia: la cruz
% tiene entrantes (solidez 0.6-0.76) y el círculo no (~0.97).
if cl == 2 || cl == 7
    if sol < 0.85, cl = 2; else, cl = 7; end
end
end

function [tcx, tcy, tth] = poseRectCharola(m)
% Centro y ángulo (eje largo) de la charola con los momentos de su máscara rellena, en px
[yy, xx] = find(m);
tcx = mean(xx);  tcy = mean(yy);
dx = xx - tcx;  dy = yy - tcy;
tth = 0.5 * atan2(2*sum(dx.*dy), sum(dx.^2) - sum(dy.^2));    % eje de mayor varianza = lado de 210 mm
end

function d = dentroCharola(toMM, cpx, tcx, tcy, tth)
% ¿El centro cpx (px del recorte) cae dentro del rectángulo de 210 x 110 mm de la charola,
% reducido 5 mm? Se usa la forma conocida y no la silueta: si una pieza toca la charola,
% sus caras oscuras y su sombra se pegan a la mancha negra, y al rellenar la silueta la
% pieza quedaría dentro y se tomaría como hueco.
[cxm, cym] = toMM(tcx, tcy);
[axm, aym] = toMM(tcx + 20*cos(tth), tcy + 20*sin(tth));
ux = axm - cxm;  uy = aym - cym;  nu = hypot(ux, uy);  ux = ux / nu;  uy = uy / nu;
[xm, ym] = toMM(cpx(1), cpx(2));
dx = xm - cxm;  dy = ym - cym;
u = dx*ux + dy*uy;  v = -dx*uy + dy*ux;
d = abs(u) <= 105 - 5 && abs(v) <= 55 - 5;
end

function [aPx, cal] = anguloAgarre(G, L, k, cpx, rPx)
% Armónico 4 del ángulo del gradiente (Sobel) solo en la ventana del poste
[h, w] = size(G);
x0 = max(2, floor(cpx(1) - rPx) - 1);  x1 = min(w-1, ceil(cpx(1) + rPx) + 1);
y0 = max(2, floor(cpx(2) - rPx) - 1);  y1 = min(h-1, ceil(cpx(2) + rPx) + 1);
W = double(G(y0-1:y1+1, x0-1:x1+1));
kH = [1 2 1; 0 0 0; -1 -2 -1];
gy = conv2(W, kH, 'valid');  gx = conv2(W, kH', 'valid');
[XX, YY] = meshgrid(x0:x1, y0:y1);                       % solo la ventana (~30x30 px)
sel = hypot(XX - cpx(1), YY - cpx(2)) <= rPx & L(y0:y1, x0:x1) == k;
mg = hypot(gx(sel), gy(sel));  ph = atan2(gy(sel), gx(sel));
Cg = sum(mg .* exp(4i * ph));
cal = abs(Cg) / max(sum(mg), eps);
aPx = rad2deg(angle(Cg)) / 4;
end

function th = orientacionArmonica(xy, k, argRef)
% Firma polar r(φ) remuestreada por longitud de arco; la fase del armónico k da el giro
d = [0; cumsum(hypot(diff(xy(:,1)), diff(xy(:,2))))];
[d, iu] = unique(d);  xy = xy(iu, :);
s = linspace(0, d(end), 361)';  s(end) = [];
p = [interp1(d, xy(:,1), s), interp1(d, xy(:,2), s)];
p = p - mean(p, 1);
R = sum(hypot(p(:,1), p(:,2)) .* exp(-1i * k * atan2(p(:,2), p(:,1))));
th = wrapPer(argRef - rad2deg(angle(R)), 360) / k;
end

function v = percentil(g, q)
cnt = imhist(g);  acum = cumsum(cnt) / numel(g);
v = find(acum >= q, 1) - 1;
end

function [x, y] = deal_xy(tform, xp, yp)
[x, y] = transformPointsForward(tform, xp, yp);
end

function s = siNo(b)
if b, s = 'OK'; else, s = 'NO'; end
end

function a = anguloRobot(T, xyArea, thRH, offX, offY)
u = 10 * [cosd(thRH), -sind(thRH)];
[x0, y0] = transformPointsForward(T, xyArea(1) - offX,        xyArea(2) - offY);
[x1, y1] = transformPointsForward(T, xyArea(1) - offX + u(1), xyArea(2) - offY + u(2));
a = atan2d(y1 - y0, x1 - x0);
end

function [R, t] = ajusteRigido(M, D)
mc = mean(M, 1);  dc = mean(D, 1);
[U, ~, V] = svd((M - mc)' * (D - dc));
R = V * diag([1 sign(det(V * U'))]) * U';
t = dc' - R * mc';
end

function w = wrapPer(a, per)
w = mod(a + per/2, per) - per/2;
end

function s = mm2PorPx(tform, cxy)
[x0, y0] = transformPointsForward(tform, cxy(1),     cxy(2));
[x1, y1] = transformPointsForward(tform, cxy(1) + 1, cxy(2));
[x2, y2] = transformPointsForward(tform, cxy(1),     cxy(2) + 1);
s = abs((x1 - x0)*(y2 - y0) - (x2 - x0)*(y1 - y0));
end

function ok = validarGeometria(id, p)
sol = p.Solidity;
asp = p.MajorAxisLength / max(p.MinorAxisLength, 1);
switch id
    case 1,            ok = sol > 0.84 && asp > 1.35 && asp < 2.30;
    case {2, 6},       ok = sol > 0.40 && sol < 0.88 && asp < 1.40;
    case {3, 4, 5, 7}, ok = sol > 0.82 && asp < 1.35;
    otherwise,         ok = false;
end
end

function [best, bestT, nodos, tOrig] = ordenPoda(pick, place, inicio, radioLibre, v, a)
% Ramificación y poda (DFS iterativo), igual que en rasp_vision.
% Cota inferior = costo parcial + arista de entrada más barata de cada pieza restante.
% Primera solución = vecino más cercano. Memoria O(n).
n = size(pick, 1);
Cdp = zeros(n);  Sp = zeros(1, n);  bloq = false(n);  fijo = 0;
for i = 1:n
    Sp(i) = tMov(hypot(pick(i,1) - inicio(1), pick(i,2) - inicio(2)), v, a);
    fijo  = fijo + tMov(hypot(pick(i,1) - place(i,1), pick(i,2) - place(i,2)), v, a);
    for j = 1:n
        dd = hypot(place(i,1) - pick(j,1), place(i,2) - pick(j,2));
        Cdp(i, j) = tMov(dd, v, a);
        bloq(i, j) = i ~= j && dd < radioLibre;
    end
end
minIn = Sp;
for j = 1:n
    for i = 1:n
        if i ~= j, minIn(j) = min(minIn(j), Cdp(i, j)); end
    end
end
% Orden fijo 1..n (solo para comparar en pantalla)
tOrig = costoOrden(1:n, Sp, Cdp, bloq) + fijo;
% Vecino más cercano -> primera cota
best = 1:n;  bestT = inf;  nodos = 0;
o = zeros(1, n);  usado = false(1, n);  c = 0;  okNN = true;
for d = 1:n
    jm = 0;  cm = inf;
    for j = 1:n
        if usado(j) || any(usado & bloq(:, j)'), continue; end
        if d == 1, cj = Sp(j); else, cj = Cdp(o(d-1), j); end
        if cj < cm, cm = cj;  jm = j; end
    end
    if jm == 0, okNN = false; break; end
    o(d) = jm;  usado(jm) = true;  c = c + cm;
end
if okNN, best = o;  bestT = c; end
% DFS con poda
o = zeros(1, n);  usado = false(1, n);  pre = zeros(1, n+1);  sig = ones(1, n+1);
d = 1;
while d >= 1
    if sig(d) > n
        d = d - 1;
        if d >= 1, usado(o(d)) = false; end
        continue
    end
    j = sig(d);  sig(d) = sig(d) + 1;
    if usado(j) || any(usado & bloq(:, j)'), continue; end
    nodos = nodos + 1;
    if d == 1, cj = Sp(j); else, cj = pre(d) + Cdp(o(d-1), j); end
    lb = cj + sum(minIn(~usado)) - minIn(j);
    if lb >= bestT, continue; end
    o(d) = j;  usado(j) = true;
    if d == n
        bestT = cj;  best = o;  usado(j) = false;
        continue
    end
    pre(d+1) = cj;  d = d + 1;  sig(d) = 1;
end
bestT = bestT + fijo;
end

function c = costoOrden(o, Sp, Cdp, bloq)
n = numel(o);
for k = 1:n-1
    if any(bloq(o(k), o(k+1:end))), c = inf;  return; end
end
c = Sp(o(1));
for k = 1:n-1
    c = c + Cdp(o(k), o(k+1));
end
end

function t = tMov(L, v, a)
if L >= v^2 / a
    t = L / v + v / a;
else
    t = 2 * sqrt(L / a);
end
end

function moverL(arm, xyz, rpy, v, a, radio, esperar)
args = {'x', xyz(1), 'y', xyz(2), 'z', xyz(3), 'roll', rpy(1), 'pitch', rpy(2), 'yaw', rpy(3), ...
        'speed', v, 'mvacc', a, 'wait', esperar};
if radio > 0, args = [args, {'radius', radio}]; end
codigo = arm.set_position(pyargs(args{:}));
if int64(codigo) ~= 0
    err = cell(arm.get_err_warn_code());
    error('Error de movimiento (código %d, controller %d).', int64(codigo), int64(err{2}{1}));
end
end

function irHome(arm, v, a)
codigo = arm.move_gohome(pyargs('speed', v, 'mvacc', a, 'wait', true));
if int64(codigo) ~= 0
    error('Falló move_gohome (código %d).', int64(codigo));
end
end

function p = posActual(arm)
res = cell(arm.get_position());
p = cellfun(@double, cell(res{2}));
end

function pinza(arm, abrir, t)
% Firmware v1.12.7: no acepta sync=false; se llama con la cola vacía (después de wait=true)
if abrir
    c = arm.open_lite6_gripper();
else
    c = arm.close_lite6_gripper();
end
if int64(c) ~= 0
    error('La pinza no respondió (código %d).', int64(c));
end
pause(t);
arm.stop_lite6_gripper();
end

function cerrarConexion(arm)
pause(0.2);
arm.disconnect();
end
