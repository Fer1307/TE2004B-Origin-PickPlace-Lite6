function rasp_vision() %#codegen
% ============================================================================
%  rasp_vision.m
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
%  Programa principal de la Raspberry Pi (etapa 2): visión, plan de pick and
%  place, ejecución y verificación final.
%
%  En la laptop (Run): solo compila y deja rasp_vision.elf en la Pi.
%  En la Pi (SSH):     DISPLAY=:0 $(find ~/MATLAB_ws -name rasp_vision.elf | head -1)
%
%  Lee de ~/pickplace/:
%    calib_cam.txt    (rasp_camera_calibration)  homografía px -> mm + recorte (ROI)
%    calib_robot.txt  (robot_calibration.m)      matriz afín mesa -> robot + offsets
%    params.txt       (a mano)                   alturas, velocidades, trims, exposición...
%  Escribe en ~/pickplace/:
%    movimientos.txt  plan que ejecuta ejecutar.py
%    objetos.ppm      piezas (sólidas) y huecos (rayas) con su color final; descartadas en gris
%    deteccion.ppm    foto recortada con lo detectado y a dónde va cada pieza
%    clases.ppm       mapa de colores clasificados (para ajustar los umbrales HSV)
%    verificacion.ppm resultado final por hueco (cruz verde = lleno, X roja = vacío)
%
%  Con moverRobot = 1 (params.txt): manda el robot a HOME antes de la foto, ejecuta
%  el plan con ejecutar.py y al final toma otra foto para revisar cada hueco.
%  Salida: 0 OK | 1 visión falló | 2 faltan archivos | 3 el robot falló | 4 hay huecos vacíos
%
%  Complejidad (N = píxeles del recorte, n = piezas <= 7):
%    visión  O(N) en tiempo y memoria: una pasada de color y un etiquetado por unión
%            de conjuntos que respeta el color
%    orden   ramificación y poda: peor caso O(n!), en la práctica cientos de nodos; memoria O(n)
% ============================================================================
%% ===================== PARÁMETROS FIJOS =====================
% Lo que cambia seguido (alturas, velocidades, trims, exposición) está en params.txt
rutaBase = '/home/origin_labs/pickplace/';   % rutas absolutas: el .elf no corre desde esta carpeta
camDev   = '/dev/video0';
nDescartar = 10;                              % cuadros a tirar mientras se aplica la exposición

% Visión (todo relativo al brillo de referencia de la foto)
fOscuro  = 0.45;                    % charola negra: gris < fOscuro * referencia
vObjetivo = 215;                    % el brillo se normaliza a este valor antes de HSV
hsvT = [ ...                        % [Hmin Hmax Smin Smax Vmin Vmax], H en [0,1)
    0.330 0.500  0.35 1.00  0.15 0.95; ... % 1 Verde    -> Rectangulo
    0.000 0.033  0.60 1.00  0.25 1.00; ... % 2 Rojo     -> Cruz   (medido en .elf: H 0.011-0.023, S ~1)
    0.640 0.810  0.16 0.85  0.30 0.95; ... % 3 Morado   -> Pentagono
    0.850 0.9999 0.30 1.00  0.35 1.00; ... % 4 Rosa     -> Cuadrado (medido: H 0.984-0.990, S ~0.78)
    0.101 0.210  0.35 1.00  0.40 1.00; ... % 5 Amarillo -> Triangulo
    0.510 0.635  0.40 1.00  0.30 1.00; ... % 6 Azul     -> Estrella
    0.034 0.100  0.50 1.00  0.35 1.00];    % 7 Naranja  -> Circulo (medido: H 0.041-0.045)
areaSTL   = [720 720 859 784 499 540 1018];      % mm2, huella de cada pieza
areaHueco = [800 810 900 850 580 565 1065];      % mm2, piso pintado visto desde arriba (medido)
tolArea   = 0.50;                                 % ±50 % de área respecto al STL o al hueco
areaCharola = 110 * 210;  tolCharola = 0.40;      % mm2 y tolerancia de la charola
areaMM    = [250 300];   margenArea = 3;          % área de trabajo (orillas exteriores de las marcas)
radioAgarre = 7;                                  % mm, ventana para medir el poste 10x10
tVistaClases = 5;  tVistaPlan = 5;                % s en el monitor: objetos clasificados, luego el plan
fLleno = 0.65;                                    % hueco lleno si sus bordes >= fLleno * los de un poste (medido: lleno >= 0.8, vacio <= 0.5)
hPoste = 19;                                      % mm: altura media del poste de una pieza ya colocada
simK   = [2 4 5 4 3 5 0];                         % simetría k: la figura se repite cada 360/k grados (0 = círculo)
argRef = [0 0 -90 180 90 -90 0];                  % grados, fase del armónico k de cada figura en su STL
huecoModelo = [-27 -25; -27 25; -27 75; 27 -75; 27 -25; 27 25; 27 75];   % mm, centro de cada hueco desde el centro de la charola (STL)
nombres = ['Rectangulo'; 'Cruz      '; 'Pentagono '; 'Cuadrado  '; ...
           'Triangulo '; 'Estrella  '; 'Circulo   '];

%% ===================== PARTE 1: LAPTOP (solo genera el .elf) =====================
if coder.target('MATLAB')
    board = targetHardware('Raspberry Pi');
    board.DeviceAddress = '10.50.126.210';
    board.Username      = 'origin_labs';
    board.Password      = getenv('PI_PASS');      % se define con setenv('PI_PASS', ...) en la consola
    board.BuildAction   = 'Build';
    deploy(board, mfilename);
    fprintf('Listo. En la Pi por SSH:\n  DISPLAY=:0 $(find ~/MATLAB_ws -name rasp_vision.elf | head -1)\n');
    return
end

%% ===================== PARTE 2: RASPBERRY PI (.elf) =====================
% ---- 0) Archivos ----
[cv, nc] = leerNumeros([rutaBase 'calib_cam.txt'], 25);
[rv, nr] = leerNumeros([rutaBase 'calib_robot.txt'], 11);
[pv, np] = leerNumeros([rutaBase 'params.txt'], 27);
if nc < 25 || nr < 11 || np < 27
    fprintf('ERROR: faltan datos (calib_cam %d/25, calib_robot %d/11, params %d/27)\n', ...
        int32(nc), int32(nr), int32(np));
    salir(int32(2));  return
end
Hcam_px2mm = reshape(cv(11:19), 3, 3)';           % H por filas
roi  = cv(20:23);
A    = reshape(rv(1:9), 3, 3)';                    % [u v 1]' = A * [x y 1]'
offX = rv(10);  offY = rv(11);
Zagarre = pv(1);  Zsoltar = pv(1) + pv(2);  Zsegura = pv(3);
roll = pv(4);  pitch = pv(5);  alcanceMax = pv(6);
trimPick = pv(7:8);  trimPlace = pv(9:10);
signoYaw = pv(11);  offsetYaw = pv(12);
vXY = pv(13);  aXY = pv(14);  vZ = pv(15);  aZ = pv(16);  tPinza = pv(17);
radioLibre = pv(18);  Hcam = pv(19);  hPieza = pv(20);  hHueco = pv(21);
inicioXY = pv(22:23);  exposicion = pv(24);  tempBlanco = pv(25);
moverRobot = pv(26) > 0;  tMostrar = pv(27);

pyCmd = ['/home/origin_labs/pickplace/.venv/bin/python /home/origin_labs/pickplace/ejecutar.py '];

% ---- 1) Robot a HOME (no debe tapar la cámara) ----
if moverRobot
    fid = fopen([rutaBase 'home.txt'], 'w');
    if fid >= 0
        fprintf(fid, 'HOME\nPINZA,ABRIR,%.2f\nFIN\n', tPinza);
        fclose(fid);
    end
    st = ejecutarShell([pyCmd rutaBase 'home.txt']);
    if st ~= 0
        fprintf('ERROR: el robot no pudo ir a HOME (codigo %d)\n', int32(st));
        salir(int32(3));  return
    end
end

% ---- 2) Foto ----
r = raspi();
w = webcam(r, 1, '1600x1200');
img = snapshot(w);
fijarCamara(camDev, exposicion, tempBlanco);
for k = 2:nDescartar
    img = snapshot(w);
end
x0r = roi(1);  y0r = roi(2);
rec = img(y0r:roi(4), x0r:roi(3), :);                        % recorte: solo el área de trabajo
Hr  = Hcam_px2mm * [1 0 x0r-1; 0 1 y0r-1; 0 0 1];            % píxel del recorte -> mm
[alto, ancho, ~] = size(rec);
gris = rgb2gray(rec);

% ---- 3) Brillo de referencia (percentil 95) y clasificación de color en UNA pasada ----
cnt = imhist(gris);  acum = cumsum(cnt) / numel(gris);  ref = 255;
for i = 1:256
    if acum(i) >= 0.95, ref = i - 1; break; end
end
kV = vObjetivo / max(ref, 1);
C = clasificar(rec, hsvT, kV);                               % uint8: 0 = nada, 1..7 = color

% ---- 4) Charola: la mancha oscura con área ~110x210 mm ----
[Lc, ncc] = bwlabel(gris < fOscuro * ref);
pc = regionprops(Lc, 'Area', 'Centroid');
kC = 0;  eMin = inf;
for k = 1:ncc
    aMM = pc(k).Area * mm2PorPx(Hr, pc(k).Centroid(1), pc(k).Centroid(2));
    e = abs(aMM - areaCharola) / areaCharola;
    if e < tolCharola && e < eMin, kC = k;  eMin = e; end
end
if kC == 0
    fprintf('ERROR: no se encontro la charola (mancha negra de ~%d mm2). Ref %d\n', int32(areaCharola), int32(ref));
    out = dibujarBorde(rec, uint8([255 0 0]));
    guardarPPM([rutaBase 'deteccion.ppm'], out);
    guardarPPM([rutaBase 'clases.ppm'], colorearClases(C));
    mostrar(r, componer(img, out, roi), tMostrar);
    salir(int32(1));  return
end
charola = imfill(Lc == kC, 'holes');
[tcx, tcy, tth] = poseRectCharola(charola);
[cxC, cyC] = aplicarH(Hr, pc(kC).Centroid(1), pc(kC).Centroid(2));

% ---- 5) Componentes de color: UN etiquetado que respeta el color ----
%      (piezas de distinto color que se tocan quedan separadas)
[L, n] = etiquetarPorColor(C, 0.35, 50);
props = regionprops(L, 'Area', 'Centroid', 'BoundingBox');

pzOK = false(7, 1);  pzPx = zeros(7, 2);  pzMM = zeros(7, 2);  pzTh = zeros(7, 1);
pzAg = zeros(7, 1);  pzCal = zeros(7, 1);  pzK = zeros(7, 1);  pzSc = -inf(7, 1);
huOK = false(7, 1);  huMM = zeros(7, 2);  huE = inf(7, 1);
dgE = inf(7, 1);  dgA = zeros(7, 1);  dgS = zeros(7, 1);  dgP = zeros(7, 1);
huK = zeros(7, 1);

for k = 1:n
    cpx = props(k).Centroid;
    [xm, ym] = aplicarH(Hr, cpx(1), cpx(2));
    if xm < margenArea || xm > areaMM(1) - margenArea || ym < margenArea || ym > areaMM(2) - margenArea
        continue                                             % fuera del área de trabajo
    end
    [cl, sol, asp] = statsComp(L, C, k, props(k).BoundingBox);
    if cl == 0, continue; end
    cl = rojoNaranjaPorForma(cl, sol);
    aMM = props(k).Area * mm2PorPx(Hr, cpx(1), cpx(2));
    enCharola = dentroCharola(Hr, cpx(1), cpx(2), tcx, tcy, tth);
    if enCharola                                             % ---- hueco ----
        e = abs(aMM - areaHueco(cl)) / areaHueco(cl);
        if e < tolArea && e < huE(cl)
            huOK(cl) = true;  huE(cl) = e;  huMM(cl, :) = [xm ym];  huK(cl) = k;
        end
    else                                                     % ---- pieza ----
        e = abs(aMM - areaSTL(cl)) / areaSTL(cl);
        if e < tolArea && validarGeometria(cl, sol, asp) && -e > pzSc(cl)
            pzSc(cl) = -e;  pzOK(cl) = true;  pzK(cl) = k;
            pzPx(cl, :) = cpx;  pzMM(cl, :) = [xm ym];
        end
        if e < dgE(cl)                                       % para explicar un [FALTA]
            dgE(cl) = e;  dgA(cl) = aMM;  dgS(cl) = sol;  dgP(cl) = asp;
        end
    end
end

% ---- 6) Orientación de cada pieza (figura y poste de agarre) ----
for cl = 1:7
    if ~pzOK(cl), continue; end
    k = pzK(cl);
    th = 0;
    if simK(cl) > 0
        th = orientacionBorde(L, k, props(k).BoundingBox, Hr, simK(cl), argRef(cl));
    end
    rPx = radioAgarre / sqrt(mm2PorPx(Hr, pzPx(cl,1), pzPx(cl,2)));
    [aPx, cal] = anguloAgarre(gris, L, k, pzPx(cl,:), rPx);
    [ux, uy] = aplicarH(Hr, pzPx(cl,1) + 10*cosd(aPx), pzPx(cl,2) + 10*sind(aPx));
    thAg = atan2d(-(uy - pzMM(cl,2)), ux - pzMM(cl,1));      % marco derecho
    if cal < 0.25, thAg = th; end                            % poste poco visible: usa la silueta
    pzTh(cl) = th;  pzAg(cl) = thAg;  pzCal(cl) = cal;
end

% ---- 7) Paralaje ----
[nx, ny] = aplicarH(Hr, 800.5 - x0r + 1, 600.5 - y0r + 1);   % centro de la imagen completa
fP = 1 - hPieza / Hcam;  fH = 1 - hHueco / Hcam;
for cl = 1:7
    pzMM(cl, :) = [nx ny] + (pzMM(cl, :) - [nx ny]) * fP;
    huMM(cl, :) = [nx ny] + (huMM(cl, :) - [nx ny]) * fH;
end

% ---- 8) Pose de la charola (Kabsch) ----
nH = sum(huOK);
if nH == 0
    fprintf('ERROR: no se detecto ningun hueco de color en la charola.\n');
    salir(int32(1));  return
end
Mh = zeros(8, 2);  Dh = zeros(8, 2);  m = 0;
for cl = 1:7
    if huOK(cl)
        m = m + 1;  Mh(m, :) = huecoModelo(cl, :);  Dh(m, :) = [huMM(cl,1) -huMM(cl,2)];
    end
end
if m < 2                                                     % 1 hueco: agrega el centro de la charola
    cB = [nx ny] + ([cxC cyC] - [nx ny]) * fH;
    m = m + 1;  Mh(m, :) = [0 0];  Dh(m, :) = [cB(1) -cB(2)];
end
[Rb, tb] = ajusteRigido(Mh(1:m, :), Dh(1:m, :));
thCharola = atan2d(Rb(2,1), Rb(1,1));
predRH = (Rb * huecoModelo' + tb)';
predHueco = [predRH(:,1) -predRH(:,2)];
resMax = 0;
for cl = 1:7
    if huOK(cl)
        resMax = max(resMax, hypot(huMM(cl,1) - predHueco(cl,1), huMM(cl,2) - predHueco(cl,2)));
    end
end
fprintf('\n=== CHAROLA ===  angulo %.1f | huecos %d/7 | residuo max %.1f mm | ref %d\n', ...
    thCharola, int32(nH), resMax, int32(ref));

% ---- 9) Coordenadas del robot, yaw y alcance ----
ids = zeros(7, 1);  nP = 0;
pickR = zeros(7, 2);  placeR = zeros(7, 2);  yawP = zeros(7, 1);  yawD = zeros(7, 1);  delta = zeros(7, 1);
fprintf('\n=== PIEZAS ===\n');
for cl = 1:7
    if ~pzOK(cl)
        if isinf(dgE(cl))
            fprintf('[FALTA] %s -> no hay ninguna mancha de ese color fuera de la charola\n', nombres(cl, :));
        else
            fprintf('[FALTA] %s -> mejor candidata: area %.0f mm2 (STL %d), solidez %.2f, proporcion %.2f\n', ...
                nombres(cl, :), dgA(cl), int32(areaSTL(cl)), dgS(cl), dgP(cl));
        end
        continue
    end
    pk = pzMM(cl, :);  pl = predHueco(cl, :);
    pR = aplicarA(A, pk(1) - offX, pk(2) - offY) + trimPick;
    dR = aplicarA(A, pl(1) - offX, pl(2) - offY) + trimPlace;
    if hypot(pR(1), pR(2)) > alcanceMax || hypot(dR(1), dR(2)) > alcanceMax
        fprintf('[OMITIDA] %s fuera de alcance (>%d mm)\n', nombres(cl, :), int32(alcanceMax));
        continue
    end
    aAg = anguloRobot(A, pk, pzAg(cl), offX, offY);
    yP  = wrapPer(signoYaw * aAg + offsetYaw, 90);
    dl  = 0;
    if simK(cl) > 0
        aPz = anguloRobot(A, pk, pzTh(cl), offX, offY);
        aHu = anguloRobot(A, pl, thCharola, offX, offY);
        dl  = wrapPer(aHu - aPz, 360 / simK(cl));
    end
    nP = nP + 1;
    ids(nP) = cl;  pickR(nP, :) = pR;  placeR(nP, :) = dR;
    yawP(nP) = yP;  yawD(nP) = yP + signoYaw * dl;  delta(nP) = dl;
    fprintf('[ OK  ] %s mm (%6.1f,%6.1f) | th %6.1f | agarre %6.1f (cal %.2f) | giro %6.1f\n', ...
        nombres(cl, :), pk(1), pk(2), pzTh(cl), wrapPer(pzAg(cl), 90), pzCal(cl), dl);
end
if nP == 0
    fprintf('ERROR: ninguna pieza valida dentro de alcance.\n');
    salir(int32(1));  return
end

% ---- 10) Orden óptimo: ramificación y poda ----
[orden, tOpt, nodos] = ordenPoda(pickR(1:nP,:), placeR(1:nP,:), inicioXY, radioLibre, vXY, aXY);
if isinf(tOpt)
    fprintf('ERROR: no hay orden valido (huecos bloqueados por piezas).\n');
    salir(int32(1));  return
end
tFijo = nP * (2*tMov(Zsegura - Zagarre, vZ, aZ) + 2*tMov(Zsegura - Zsoltar, vZ, aZ) + 2*tPinza);
fprintf('\n=== PLAN (%d piezas) ===  traslados %.1f s | total ~%.1f s | nodos explorados %d\n', ...
    int32(nP), tOpt, tOpt + tFijo, int32(nodos));
for q = 1:nP
    i = orden(q);
    fprintf('%d. %s pick (%6.1f,%6.1f) yaw %6.1f -> place (%6.1f,%6.1f) yaw %6.1f\n', int32(q), ...
        nombres(ids(i), :), pickR(i,1), pickR(i,2), yawP(i), placeR(i,1), placeR(i,2), yawD(i));
end

% ---- 11) movimientos.txt (.tmp -> rename) ----
rutaTmp = [rutaBase 'movimientos.tmp'];
fid = fopen(rutaTmp, 'w');
if fid < 0
    fprintf('ERROR: no se pudo escribir %s\n', rutaTmp);
    salir(int32(1));  return
end
fprintf(fid, '# movimientos.txt - rasp_vision | piezas %d | t_est %.1f s\n', int32(nP), tOpt + tFijo);
fprintf(fid, 'HOME\n');
for q = 1:nP
    i = orden(q);
    escribirMov(fid, pickR(i,:),  Zsegura, roll, pitch, yawP(i), vXY, aXY);
    escribirMov(fid, pickR(i,:),  Zagarre, roll, pitch, yawP(i), vZ,  aZ);
    fprintf(fid, 'PINZA,CERRAR,%.2f\n', tPinza);
    escribirMov(fid, pickR(i,:),  Zsegura, roll, pitch, yawP(i), vZ,  aZ);
    escribirMov(fid, placeR(i,:), Zsegura, roll, pitch, yawD(i), vXY, aXY);
    escribirMov(fid, placeR(i,:), Zsoltar, roll, pitch, yawD(i), vZ,  aZ);
    fprintf(fid, 'PINZA,ABRIR,%.2f\n', tPinza);
end
iU = orden(nP);
escribirMov(fid, placeR(iU,:), Zsegura, roll, pitch, yawD(iU), vZ, aZ);
fprintf(fid, 'HOME\nFIN\n');
fclose(fid);
renombrar(rutaTmp, [rutaBase 'movimientos.txt']);
fprintf('movimientos.txt listo.\n');

% ---- 12) Imagen de resultado: monitor + deteccion.ppm ----
out = rec;
Hinv = inv(Hr);
for cl = 1:7
    if ~pzOK(cl), continue; end
    out = pintarBorde(out, L, pzK(cl), props(pzK(cl)).BoundingBox, uint8([255 255 0]));   % amarillo
    c0 = pzPx(cl, :);
    [qx, qy] = aplicarH(Hinv, pzMM(cl,1) + 15*cosd(pzTh(cl)), pzMM(cl,2) - 15*sind(pzTh(cl)));
    out = dibujarLinea(out, c0, [qx qy], uint8([255 0 0]));                                % rojo: eje figura
    [qx, qy] = aplicarH(Hinv, pzMM(cl,1) + 10*cosd(pzAg(cl)), pzMM(cl,2) - 10*sind(pzAg(cl)));
    out = dibujarLinea(out, c0, [qx qy], uint8([0 255 255]));                              % cian: agarre
    [hx, hy] = aplicarH(Hinv, predHueco(cl,1), predHueco(cl,2));
    out = dibujarCruz(out, hx, hy, uint8([255 0 255]));                                    % magenta: hueco
    out = dibujarLinea(out, c0, [hx hy], uint8([255 0 255]));
end
guardarPPM([rutaBase 'deteccion.ppm'], out);
guardarPPM([rutaBase 'clases.ppm'], colorearClases(C));
vista = vistaObjetos(rec, L, n, pzOK, pzK, huOK, huK);
guardarPPM([rutaBase 'objetos.ppm'], vista);
mostrar(r, componer(img, vista, roi), tVistaClases);   % 1) cómo se clasificó cada mancha
mostrar(r, componer(img, out, roi), tVistaPlan);       % 2) a dónde va cada pieza

% ---- 13) Ejecutar en el robot ----
if moverRobot
    fprintf('Ejecutando en el robot...\n');
    st = ejecutarShell([pyCmd rutaBase 'movimientos.txt']);
    if st ~= 0
        fprintf('ERROR: ejecutar.py termino con codigo %d\n', int32(st));
        salir(int32(3));  return
    end

    % ---- 14) Verificación final con la cámara (el robot ya está en HOME) ----
    % Una pieza colocada se ve del mismo color que su hueco, así que el color no basta.
    % Se usa el POSTE 10x10: en un hueco lleno hay bordes fuertes en el centro; en uno
    % vacío el piso pintado es liso. La referencia es la "energía" de bordes de los postes
    % medida en las piezas de la primera foto (se adapta a la luz de cada corrida).
    fprintf('\n=== VERIFICACION ===\n');
    img2 = snapshot(w);
    for k = 2:nDescartar
        img2 = snapshot(w);
    end
    rec2 = img2(y0r:roi(4), x0r:roi(3), :);
    g2 = rgb2gray(rec2);
    eP = zeros(1, 7);  nE = 0;
    for cl = 1:7
        if pzOK(cl)
            nE = nE + 1;
            eP(nE) = energiaBordes(gris, pzPx(cl,1), pzPx(cl,2), ...
                radioAgarre / sqrt(mm2PorPx(Hr, pzPx(cl,1), pzPx(cl,2))));
        end
    end
    eRef = 1;
    if nE > 0, eRef = median(eP(1:nE)); end
    % Piezas que siguen fuera de la charola
    cnt2 = imhist(g2);  acum2 = cumsum(cnt2) / numel(g2);  ref2 = 255;
    for i = 1:256
        if acum2(i) >= 0.95, ref2 = i - 1; break; end
    end
    C2 = clasificar(rec2, hsvT, vObjetivo / max(ref2, 1));
    charola2 = buscarCharola(g2, fOscuro * ref2, Hr, areaCharola, tolCharola);
    tcx2 = tcx;  tcy2 = tcy;  tth2 = tth;
    if any(charola2(:)), [tcx2, tcy2, tth2] = poseRectCharola(charola2); end
    [L2, n2] = etiquetarPorColor(C2, 0.35, 50);
    props2 = regionprops(L2, 'Area', 'Centroid', 'BoundingBox');
    fuera = false(7, 1);
    for k = 1:n2
        cpx = props2(k).Centroid;
        [xm, ym] = aplicarH(Hr, cpx(1), cpx(2));
        if xm < margenArea || xm > areaMM(1) - margenArea || ym < margenArea || ym > areaMM(2) - margenArea
            continue
        end
        if dentroCharola(Hr, cpx(1), cpx(2), tcx2, tcy2, tth2), continue; end
        [cl, sol, asp] = statsComp(L2, C2, k, props2(k).BoundingBox);
        if cl == 0, continue; end
        cl = rojoNaranjaPorForma(cl, sol);
        aMM = props2(k).Area * mm2PorPx(Hr, cpx(1), cpx(2));
        if abs(aMM - areaSTL(cl)) / areaSTL(cl) < tolArea && validarGeometria(cl, sol, asp)
            fuera(cl) = true;
        end
    end
    % Cada hueco: ¿hay poste en su centro?
    out2 = rec2;  vacios = 0;
    fV = 1 - hPoste / Hcam;                             % el poste se ve desplazado por el paralaje
    for cl = 1:7
        pv = [nx ny] + (predHueco(cl, :) - [nx ny]) / fV;
        [hx, hy] = aplicarH(Hinv, pv(1), pv(2));
        rPx = radioAgarre / sqrt(mm2PorPx(Hr, hx, hy));
        e = energiaBordes(g2, hx, hy, rPx);
        enPlan = false;
        for q = 1:nP
            if ids(q) == cl, enPlan = true; end
        end
        lleno = e >= fLleno * eRef && ~fuera(cl);
        if lleno
            fprintf('[ LLENO ] %s  (bordes %.0f / ref %.0f)\n', nombres(cl, :), e, eRef);
            out2 = dibujarCruz(out2, hx, hy, uint8([0 255 0]));
        else
            vacios = vacios + 1;
            fprintf('[ VACIO ] %s  (bordes %.0f / ref %.0f) -> ', nombres(cl, :), e, eRef);
            if fuera(cl)
                fprintf('la pieza sigue fuera de la charola\n');
            elseif ~enPlan
                fprintf('la pieza no se detecto al inicio\n');
            else
                fprintf('sin poste en el hueco (se cayo o quedo mal)\n');
            end
            out2 = dibujarCruz(out2, hx, hy, uint8([255 0 0]));
            out2 = dibujarLinea(out2, [hx-12 hy-12], [hx+12 hy+12], uint8([255 0 0]));
            out2 = dibujarLinea(out2, [hx-12 hy+12], [hx+12 hy-12], uint8([255 0 0]));
        end
    end
    guardarPPM([rutaBase 'verificacion.ppm'], out2);
    if vacios > 0
        fprintf('AVISO: %d hueco(s) vacio(s). Revisa verificacion.ppm (X roja).\n', int32(vacios));
        out2 = dibujarBorde(out2, uint8([255 0 0]));
    else
        fprintf('OK: los 7 huecos estan llenos.\n');
        out2 = dibujarBorde(out2, uint8([0 255 0]));
    end
    mostrar(r, componer(img2, out2, roi), tMostrar);
    if vacios > 0
        salir(int32(4));  return
    end
else
    fprintf('moverRobot = 0: solo se genero el plan. Prueba con:\n  %s%smovimientos.txt --seco\n', pyCmd, rutaBase);
end
salir(int32(0));
end

%% ===================== VISIÓN =====================
function C = clasificar(rec, T, kV)
% Una pasada: cada píxel -> 0 (nada) o 1..7 (color). Brillo normalizado con kV.
[h, w, ~] = size(rec);
C = zeros(h, w, 'uint8');
for x = 1:w
    for y = 1:h
        r = double(rec(y,x,1));  g = double(rec(y,x,2));  b = double(rec(y,x,3));
        mx = max(r, max(g, b));  mn = min(r, min(g, b));
        if mx <= 0, continue; end
        d = mx - mn;
        s = d / mx;
        v = min(1, mx * kV / 255);
        if d <= 0, continue; end
        if mx == r
            hh = (g - b) / d;  if hh < 0, hh = hh + 6; end
        elseif mx == g
            hh = (b - r) / d + 2;
        else
            hh = (r - g) / d + 4;
        end
        hh = hh / 6;
        for c = 1:7
            if T(c,1) <= T(c,2)
                okH = hh >= T(c,1) && hh <= T(c,2);
            else
                okH = hh >= T(c,1) || hh <= T(c,2);
            end
            if okH && s >= T(c,3) && s <= T(c,4) && v >= T(c,5) && v <= T(c,6)
                C(y,x) = uint8(c);
                break
            end
        end
    end
end
end

function [cl, sol, asp] = statsComp(L, C, k, bb)
% Color por mayoría, solidez (área / envolvente convexa) y proporción de ejes
[h, w] = size(L);
c0 = max(1, round(bb(1) + 0.5));  c1 = min(w, round(bb(1) + bb(3) - 0.5));
r0 = max(1, round(bb(2) + 0.5));  r1 = min(h, round(bb(2) + bb(4) - 0.5));
votos = zeros(1, 7);
nR = r1 - r0 + 1;
pts = zeros(4 * nR, 2);  np = 0;
a = 0;  sx = 0;  sy = 0;  sxx = 0;  syy = 0;  sxy = 0;
for y = r0:r1
    xi = 0;  xd = 0;
    for x = c0:c1
        if L(y, x) == k
            a = a + 1;  sx = sx + x;  sy = sy + y;
            sxx = sxx + x*x;  syy = syy + y*y;  sxy = sxy + x*y;
            cc = C(y, x);
            if cc > 0, votos(cc) = votos(cc) + 1; end
            if xi == 0, xi = x; end
            xd = x;
        end
    end
    if xi > 0                                      % extremos de la fila -> puntos de la envolvente
        pts(np+1, :) = [xi-0.5 y-0.5];  pts(np+2, :) = [xi-0.5 y+0.5];
        pts(np+3, :) = [xd+0.5 y-0.5];  pts(np+4, :) = [xd+0.5 y+0.5];
        np = np + 4;
    end
end
[vm, cl] = max(votos);
if vm == 0, cl = 0; end
sol = 0;  asp = 1;
if a > 0 && np >= 3
    sol = a / max(areaEnvolvente(pts(1:np, :)), 1);
    mx = sx / a;  my = sy / a;
    cxx = sxx / a - mx*mx + 1/12;  cyy = syy / a - my*my + 1/12;  cxy = sxy / a - mx*my;
    t = sqrt(((cxx - cyy) / 2)^2 + cxy^2);
    l1 = (cxx + cyy) / 2 + t;  l2 = max((cxx + cyy) / 2 - t, 1e-9);
    asp = sqrt(l1 / l2);
end
end

function A = areaEnvolvente(p)
% Envolvente convexa (cadena monótona de Andrew) y su área (fórmula del zapato)
[~, ix] = sort(p(:,1) + 1e-6 * p(:,2));
p = p(ix, :);
n = size(p, 1);
H = zeros(2*n, 2);  k = 0;
for i = 1:n
    while k >= 2 && cruz(H(k-1,:), H(k,:), p(i,:)) <= 0, k = k - 1; end
    k = k + 1;  H(k, :) = p(i, :);
end
t = k + 1;
for i = n-1:-1:1
    while k >= t && cruz(H(k-1,:), H(k,:), p(i,:)) <= 0, k = k - 1; end
    k = k + 1;  H(k, :) = p(i, :);
end
A = 0;
for i = 1:k-1
    A = A + H(i,1) * H(i+1,2) - H(i+1,1) * H(i,2);
end
A = abs(A) / 2;
end

function c = cruz(o, a, b)
c = (a(1) - o(1)) * (b(2) - o(2)) - (a(2) - o(2)) * (b(1) - o(1));
end

function cl = rojoNaranjaPorForma(cl, sol)
% Rojo (cruz) y naranja (círculo) cambian de tono con la luz y se enciman (medido: con más
% luz la cruz llega a H 0.029-0.040, el rango del círculo). La forma no cambia: la cruz
% tiene entrantes (solidez 0.6-0.76) y el círculo no (~0.97).
if cl == 2 || cl == 7
    if sol < 0.85, cl = 2; else, cl = 7; end
end
end

function ok = validarGeometria(id, sol, asp)
switch id
    case 1,     ok = sol > 0.84 && asp > 1.35 && asp < 2.30;
    case {2,6}, ok = sol > 0.40 && sol < 0.88 && asp < 1.40;
    otherwise,  ok = sol > 0.82 && asp < 1.35;
end
end

function th = orientacionBorde(L, k, bb, Hr, kSim, argRef)
% Armónico k de la firma polar usando los píxeles del borde (no requiere ordenarlos).
% Validado contra los STL: error < 0.7° frente al contorno ordenado.
[h, w] = size(L);
c0 = max(1, round(bb(1) + 0.5));  c1 = min(w, round(bb(1) + bb(3) - 0.5));
r0 = max(1, round(bb(2) + 0.5));  r1 = min(h, round(bb(2) + bb(4) - 0.5));
nMax = (c1 - c0 + 1) * (r1 - r0 + 1);
P = zeros(nMax, 2);  np = 0;
for y = r0:r1
    for x = c0:c1
        if L(y, x) ~= k, continue; end
        borde = x == 1 || y == 1 || x == w || y == h;
        if ~borde
            borde = L(y-1,x) ~= k || L(y+1,x) ~= k || L(y,x-1) ~= k || L(y,x+1) ~= k;
        end
        if borde
            [xm, ym] = aplicarH(Hr, x, y);
            np = np + 1;  P(np, :) = [xm -ym];                 % marco derecho
        end
    end
end
th = 0;
if np < 8, return; end
P = P(1:np, :);
mxy = mean(P, 1);
re = 0;  im = 0;
for i = 1:np
    dx = P(i,1) - mxy(1);  dy = P(i,2) - mxy(2);
    rr = hypot(dx, dy);  ph = atan2(dy, dx);
    re = re + rr * cos(kSim * ph);  im = im - rr * sin(kSim * ph);
end
th = wrapPer(argRef - atan2d(im, re), 360) / kSim;
end

function [aPx, cal] = anguloAgarre(G, L, k, cpx, rPx)
% Orientación del poste 10x10: armónico 4 del ángulo del gradiente (Sobel) cerca del centro
[h, w] = size(G);
x0 = max(2, floor(cpx(1) - rPx));  x1 = min(w-1, ceil(cpx(1) + rPx));
y0 = max(2, floor(cpx(2) - rPx));  y1 = min(h-1, ceil(cpx(2) + rPx));
re = 0;  im = 0;  sm = 0;
for x = x0:x1
    for y = y0:y1
        if L(y, x) ~= k || hypot(x - cpx(1), y - cpx(2)) > rPx, continue; end
        gx = (double(G(y-1,x+1)) + 2*double(G(y,x+1)) + double(G(y+1,x+1))) ...
           - (double(G(y-1,x-1)) + 2*double(G(y,x-1)) + double(G(y+1,x-1)));
        gy = (double(G(y+1,x-1)) + 2*double(G(y+1,x)) + double(G(y+1,x+1))) ...
           - (double(G(y-1,x-1)) + 2*double(G(y-1,x)) + double(G(y-1,x+1)));
        mg = hypot(gx, gy);  ph = atan2(gy, gx);
        re = re + mg * cos(4*ph);  im = im + mg * sin(4*ph);  sm = sm + mg;
    end
end
cal = hypot(re, im) / max(sm, eps);
aPx = atan2d(im, re) / 4;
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

function e = energiaBordes(G, cx, cy, rPx)
% Promedio de la magnitud del gradiente (Sobel) en un círculo de radio rPx
[h, w] = size(G);
x0 = max(2, floor(cx - rPx));  x1 = min(w-1, ceil(cx + rPx));
y0 = max(2, floor(cy - rPx));  y1 = min(h-1, ceil(cy + rPx));
sm = 0;  nn = 0;
for x = x0:x1
    for y = y0:y1
        if hypot(x - cx, y - cy) > rPx, continue; end
        gx = (double(G(y-1,x+1)) + 2*double(G(y,x+1)) + double(G(y+1,x+1))) ...
           - (double(G(y-1,x-1)) + 2*double(G(y,x-1)) + double(G(y+1,x-1)));
        gy = (double(G(y+1,x-1)) + 2*double(G(y+1,x)) + double(G(y+1,x+1))) ...
           - (double(G(y-1,x-1)) + 2*double(G(y-1,x)) + double(G(y-1,x+1)));
        sm = sm + hypot(gx, gy);  nn = nn + 1;
    end
end
e = sm / max(nn, 1);
end

function [tcx, tcy, tth] = poseRectCharola(m)
% Centro y ángulo (eje largo) de la charola con los momentos de su máscara rellena, en px
[h, w] = size(m);
n = 0;  sx = 0;  sy = 0;
for x = 1:w
    for y = 1:h
        if m(y, x), n = n + 1;  sx = sx + x;  sy = sy + y; end
    end
end
tcx = sx / max(n, 1);  tcy = sy / max(n, 1);
cxx = 0;  cyy = 0;  cxy = 0;
for x = 1:w
    for y = 1:h
        if m(y, x)
            dx = x - tcx;  dy = y - tcy;
            cxx = cxx + dx*dx;  cyy = cyy + dy*dy;  cxy = cxy + dx*dy;
        end
    end
end
tth = 0.5 * atan2(2*cxy, cxx - cyy);              % eje de mayor varianza = lado de 210 mm
end

function d = dentroCharola(Hr, px, py, tcx, tcy, tth)
% ¿El punto (px, py) cae dentro del rectángulo de 210 x 110 mm de la charola, reducido 5 mm?
% Se usa la FORMA conocida y no la silueta: si una pieza toca la charola, sus caras oscuras
% y su sombra se pegan a la mancha negra, y al rellenar la silueta la pieza quedaría dentro
% y se tomaría como hueco.
[cxm, cym] = aplicarH(Hr, tcx, tcy);
[axm, aym] = aplicarH(Hr, tcx + 20*cos(tth), tcy + 20*sin(tth));
ux = axm - cxm;  uy = aym - cym;  nu = hypot(ux, uy);  ux = ux / nu;  uy = uy / nu;
[xm, ym] = aplicarH(Hr, px, py);
dx = xm - cxm;  dy = ym - cym;
u = dx*ux + dy*uy;  v = -dx*uy + dy*ux;
d = abs(u) <= 105 - 5 && abs(v) <= 55 - 5;
end

function m = buscarCharola(g, umbral, Hr, areaCharola, tolCharola)
% Mancha oscura con área ~110x210 mm (rellena); todo falso si no la encuentra
[Lc, nc] = bwlabel(g < umbral);
pc = regionprops(Lc, 'Area', 'Centroid');
kC = 0;  eMin = inf;
for k = 1:nc
    aMM = pc(k).Area * mm2PorPx(Hr, pc(k).Centroid(1), pc(k).Centroid(2));
    e = abs(aMM - areaCharola) / areaCharola;
    if e < tolCharola && e < eMin, kC = k;  eMin = e; end
end
if kC == 0
    m = false(size(g));
else
    m = imfill(Lc == kC, 'holes');
end
end

%% ===================== GEOMETRÍA Y PLAN =====================
function [R, t] = ajusteRigido(M, D)
mc = mean(M, 1);  dc = mean(D, 1);
[U, ~, V] = svd((M - mc)' * (D - dc));
R = V * diag([1 sign(det(V * U'))]) * U';
t = dc' - R * mc';
end

function a = anguloRobot(A, xyArea, thRH, offX, offY)
u = 10 * [cosd(thRH), -sind(thRH)];
p0 = aplicarA(A, xyArea(1) - offX,        xyArea(2) - offY);
p1 = aplicarA(A, xyArea(1) - offX + u(1), xyArea(2) - offY + u(2));
a = atan2d(p1(2) - p0(2), p1(1) - p0(1));
end

function p = aplicarA(A, x, y)
q = A * [x; y; 1];
p = [q(1) q(2)];
end

function [best, bestT, nodos] = ordenPoda(pick, place, inicio, radioLibre, v, a)
% Ramificación y poda (DFS iterativo). Costo = traslados en XY con perfil trapezoidal.
% Cota inferior = costo parcial + suma de la arista de entrada más barata de cada pieza restante.
% Arranca con el vecino más cercano como primera solución para podar desde el inicio.
n = size(pick, 1);
Cdp = zeros(n, n);  Sp = zeros(1, n);  bloq = false(n, n);  fijo = 0;
for i = 1:n
    Sp(i) = tMov(hypot(pick(i,1) - inicio(1), pick(i,2) - inicio(2)), v, a);
    fijo = fijo + tMov(hypot(pick(i,1) - place(i,1), pick(i,2) - place(i,2)), v, a);
    for j = 1:n
        dd = hypot(place(i,1) - pick(j,1), place(i,2) - pick(j,2));
        Cdp(i, j) = tMov(dd, v, a);
        bloq(i, j) = i ~= j && dd < radioLibre;     % soltar i encima de la pieza j aún no recogida
    end
end
minIn = Sp;
for j = 1:n
    for i = 1:n
        if i ~= j, minIn(j) = min(minIn(j), Cdp(i, j)); end
    end
end
% Vecino más cercano (respetando bloqueos) -> primera cota
best = 1:n;  bestT = inf;  nodos = 0;
o = zeros(1, n);  usado = false(1, n);  c = 0;  okNN = true;
for d = 1:n
    jm = 0;  cm = inf;
    for j = 1:n
        if usado(j) || ~factible(bloq, usado, j), continue; end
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
    if usado(j) || ~factible(bloq, usado, j), continue; end
    nodos = nodos + 1;
    if d == 1, cj = pre(1) + Sp(j); else, cj = pre(d) + Cdp(o(d-1), j); end
    lb = cj;
    for m = 1:n
        if ~usado(m) && m ~= j, lb = lb + minIn(m); end
    end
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

function ok = factible(bloq, usado, j)
% j no puede ir después de una pieza i cuyo hueco quede encima de j
ok = true;
for i = 1:numel(usado)
    if usado(i) && bloq(i, j), ok = false; return; end
end
end

function t = tMov(L, v, a)
if L >= v^2 / a
    t = L / v + v / a;
else
    t = 2 * sqrt(L / a);
end
end

function w = wrapPer(a, per)
w = mod(a + per/2, per) - per/2;
end

function escribirMov(fid, xy, z, ro, pi_, ya, v, a)
fprintf(fid, 'MOV,%.2f,%.2f,%.2f,%.1f,%.1f,%.2f,%.0f,%.0f\n', xy(1), xy(2), z, ro, pi_, ya, v, a);
end

%% ===================== UTILIDADES =====================
function [xo, yo] = aplicarH(M, x, y)
p = M * [x; y; 1];
xo = p(1) / p(3);  yo = p(2) / p(3);
end

function s = mm2PorPx(H, x, y)
[x0, y0] = aplicarH(H, x, y);
[x1, y1] = aplicarH(H, x + 1, y);
[x2, y2] = aplicarH(H, x, y + 1);
s = abs((x1 - x0)*(y2 - y0) - (x2 - x0)*(y1 - y0));
end

function [v, n] = leerNumeros(ruta, nMax)
% Lee hasta nMax números de un .txt; ignora todo lo que va después de '#'
v = zeros(1, nMax);  n = 0;
fid = fopen(ruta, 'r');
if fid < 0, return; end
buf = fread(fid, [1 16384], 'uint8=>char');
fclose(fid);
tok = blanks(40);  lt = 0;  enComentario = false;
for i = 1:numel(buf) + 1
    if i <= numel(buf), ch = buf(i); else, ch = char(10); end
    if ch == '#', enComentario = true; end
    if ch == char(10), enComentario = false; end
    esNum = ~enComentario && ((ch >= '0' && ch <= '9') || ch == '.' || ch == '-' || ch == '+' || ch == 'e' || ch == 'E');
    if esNum && lt < 40
        lt = lt + 1;  tok(lt) = ch;
    elseif lt > 0
        val = real(str2double(tok(1:lt)));          % en codegen str2double regresa complejo
        if ~isnan(val) && n < nMax
            n = n + 1;  v(n) = val;
        end
        lt = 0;
    end
end
end

function st = ejecutarShell(cmd)
st = int32(0);
if coder.target('MATLAB')
    st = int32(system(cmd));
else
    coder.cinclude('stdlib.h');
    st = coder.ceval('system', [cmd char(0)]);
    st = idivide(st, int32(256));                % código de salida del proceso
end
end

function fijarCamara(dev, expo, temp)
if expo > 0
    ejecutarShell(sprintf('v4l2-ctl -d %s -c auto_exposure=1 -c exposure_time_absolute=%d', dev, int32(expo)));
else
    ejecutarShell(sprintf('v4l2-ctl -d %s -c auto_exposure=3', dev));
end
if temp > 0
    ejecutarShell(sprintf('v4l2-ctl -d %s -c white_balance_automatic=0 -c white_balance_temperature=%d', dev, int32(temp)));
else
    ejecutarShell(sprintf('v4l2-ctl -d %s -c white_balance_automatic=1', dev));
end
end

function full = componer(img, out, roi)
% Pega el recorte procesado en la foto completa (tamaño fijo, lo pide displayImage)
full = img;
full(roi(2):roi(4), roi(1):roi(3), :) = out;
full = dibujarLinea(full, [roi(1) roi(2)], [roi(3) roi(2)], uint8([0 255 255]));
full = dibujarLinea(full, [roi(3) roi(2)], [roi(3) roi(4)], uint8([0 255 255]));
full = dibujarLinea(full, [roi(3) roi(4)], [roi(1) roi(4)], uint8([0 255 255]));
full = dibujarLinea(full, [roi(1) roi(4)], [roi(1) roi(2)], uint8([0 255 255]));
end

function mostrar(r, full, t)
% Muestra a media resolución (800x600) durante t segundos
out = full(1:2:end, 1:2:end, :);
tic;
while toc < t
    displayImage(r, out, 'Title', 'Vision pick and place');
    pause(0.2);
end
end

function out = vistaObjetos(rec, L, n, pzOK, pzK, huOK, huK)
% Vista para explicar la clasificación, sobre la foto oscurecida:
%   PIEZA aceptada -> rellena de su color, con contorno blanco
%   HUECO aceptado -> rayas diagonales de su color, con contorno blanco
%   mancha de color DESCARTADA (área/forma/fuera del área) -> gris
pal = [0 200 0; 255 0 0; 150 0 200; 255 100 200; 255 220 0; 0 90 255; 255 130 0];
rol = zeros(1, n);  clk = zeros(1, n);            % rol: 1 = pieza, 2 = hueco
for cl = 1:7
    if pzOK(cl) && pzK(cl) > 0, rol(pzK(cl)) = 1;  clk(pzK(cl)) = cl; end
    if huOK(cl) && huK(cl) > 0, rol(huK(cl)) = 2;  clk(huK(cl)) = cl; end
end
[h, w, ~] = size(rec);
out = zeros(h, w, 3, 'uint8');
for x = 1:w
    for y = 1:h
        k = L(y, x);
        f = double(reshape(rec(y, x, :), 1, 3));
        if k == 0
            c = 0.35 * f;                                         % fondo oscurecido
        elseif rol(k) == 0
            c = 0.5 * f + 0.5 * [128 128 128];                    % descartada
        else
            col = pal(clk(k), :);
            borde = x == 1 || y == 1 || x == w || y == h;
            if ~borde
                borde = L(y-1,x) ~= k || L(y+1,x) ~= k || L(y,x-1) ~= k || L(y,x+1) ~= k;
            end
            if borde
                c = [255 255 255];
            elseif rol(k) == 1
                c = 0.25 * f + 0.75 * col;                        % pieza: color sólido
            elseif mod(x + y, 10) < 5
                c = col;                                          % hueco: rayas
            else
                c = 0.35 * f;
            end
        end
        out(y, x, :) = reshape(uint8(c), 1, 1, 3);
    end
end
end

function out = colorearClases(C)
pal = uint8([0 0 0; 0 200 0; 255 0 0; 150 0 200; 255 100 200; 255 220 0; 0 90 255; 255 130 0]);
[h, w] = size(C);
out = zeros(h, w, 3, 'uint8');
for x = 1:w
    for y = 1:h
        out(y, x, :) = reshape(pal(double(C(y,x)) + 1, :), 1, 1, 3);
    end
end
end

function out = pintarBorde(out, L, k, bb, col)
[h, w] = size(L);
c0 = max(2, round(bb(1) + 0.5));  c1 = min(w-1, round(bb(1) + bb(3) - 0.5));
r0 = max(2, round(bb(2) + 0.5));  r1 = min(h-1, round(bb(2) + bb(4) - 0.5));
for y = r0:r1
    for x = c0:c1
        if L(y,x) == k && (L(y-1,x) ~= k || L(y+1,x) ~= k || L(y,x-1) ~= k || L(y,x+1) ~= k)
            out(y, x, :) = reshape(col, 1, 1, 3);
        end
    end
end
end

function out = dibujarBorde(img, col)
[h, w, ~] = size(img);
out = img;
out = dibujarLinea(out, [2 2], [w-1 2], col);
out = dibujarLinea(out, [w-1 2], [w-1 h-1], col);
out = dibujarLinea(out, [w-1 h-1], [2 h-1], col);
out = dibujarLinea(out, [2 h-1], [2 2], col);
end

function img = dibujarCruz(img, cx, cy, col)
[h, w, ~] = size(img);
x = round(cx);  y = round(cy);
if x < 1 || x > w || y < 1 || y > h, return; end
for ch = 1:3
    img(max(1,y-8):min(h,y+8), max(1,x-1):min(w,x+1), ch) = col(ch);
    img(max(1,y-1):min(h,y+1), max(1,x-8):min(w,x+8), ch) = col(ch);
end
end

function img = dibujarLinea(img, p, q, col)
[h, w, ~] = size(img);
n = ceil(max(abs(q(1) - p(1)), abs(q(2) - p(2)))) + 1;
for t = 0:n
    x = round(p(1) + (q(1) - p(1)) * t / n);
    y = round(p(2) + (q(2) - p(2)) * t / n);
    if x >= 1 && x <= w && y >= 1 && y <= h
        img(y, x, :) = reshape(col, 1, 1, 3);
    end
end
end

function guardarPPM(ruta, img)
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
if ~coder.target('MATLAB')
    coder.cinclude('stdlib.h');
    coder.ceval('exit', codigo);
end
end