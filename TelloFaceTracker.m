function TelloFaceTracker()
% TelloFaceTracker - sledzenie twarzy dronem DJI Tello (MATLAB Support Package for Ryze)
%
% Tryby pracy:
%   SLEDZENIE   - twarz widoczna: dron ja wycentrowuje i trzyma dystans; gdy jest OK - WISI
%   OCZEKIWANIE - twarz chwilowo zgubiona (do 1.5 s): dron wisi w miejscu
%   PATROL      - twarz zgubiona dluzej: skan 360 (co 45 deg), wybor kierunku
%                 z najwiekszym detalem obrazu (nie sciany), lot krotkimi krokami

%parametry:
    cfg.scale             = 0.5;    % skala obrazu roboczego/wyswietlanego (480x360)
    cfg.detectEvery       = 2;      % detekcja twarzy co N-ta klatke podczas sledzenia
    cfg.minFacePx         = 38;     % min. rozmiar twarzy [px]
    cfg.maxFacePx         = 220;    % max. rozmiar twarzy [px]
    cfg.mergeThreshold    = 5;      % prog laczenia detekcji Viola-Jones
    cfg.confirmDetections = 3;      % ile kolejnych klatek potwierdza twarz po utracie

    cfg.faceFreshSec      = 0.6;    % tyle sekund ostatnia detekcja jest "swieza" (SLEDZENIE)
    cfg.lostGraceSec      = 1.5;    % po tylu sekundach bez potwierdzonej twarzy -> PATROL

    cfg.targetFaceFrac    = 0.135;  % docelowa szerokosc twarzy jako ulamek szerokosci kadru
    cfg.tolX              = 0.08;   % tolerancja wycentrowania w poziomie
    cfg.tolY              = 0.12;   % tolerancja wycentrowania w pionie
    cfg.tolSize           = 0.04;   % tolerancja rozmiaru twarzy
    cfg.hFovDeg           = 80;     % poziomy kat widzenia kamery Tello
    cfg.yawMinDeg         = 10;     % min./max. pojedynczy obrot podczas sledzenia
    cfg.yawMaxDeg         = 45;
    cfg.yawRightSign      = -1;     % twarz po prawej -> turn(znak*kat). Jesli ucieka od twarzy, zmien na +1
    cfg.stepM             = 0.2;    % krok ruchu [m] (Ryze: minimum 0.2 m)

    cfg.turnBaseSec       = 0.6;
    cfg.turnDegPerSec     = 80;
    cfg.turnSettleSec     = 0.6;    % czas stabilnego podgladu po obrocie (na zlapanie twarzy)
    cfg.moveBusySec       = 1.3;
    cfg.settleSec         = 0.35;   % czas stabilizacji obrazu po ruchu

    % --- WYSOKOSC STARTU I PULAP ---
    cfg.takeoffHeightM    = 1.5;    % docelowa wysokosc zaraz po starcie [m]
    cfg.minHeight         = 0.6;    % dolny limit wysokosci [m]
    cfg.maxHeight         = 2.5;    % gorny limit wysokosci [m]

    cfg.scanStepDeg       = 45;     % krok obrotu w skanie patrolu (360 podzielne przez ten kat)
    cfg.patrolFlySteps    = 4;      % ile krokow po 0.2 m lecimy w wybranym kierunku
    cfg.wallSharpMin      = 15;     % ponizej tej "ostrosci" srodek kadru = sciana

    cfg.crashDetect       = true;   % wykrywanie uderzenia po przechyleniu
    cfg.tiltCrashDeg      = 25;     % przechylenie uznawane za uderzenie
    cfg.tiltIdx           = [2 3];  % elementy readOrientation odpowiadajace za pitch i roll

    cfg.freezeSec         = 3.0;    % brak NOWEJ klatki przez tyle sekund = restart kamery
    cfg.rawStop           = false;
    cfg.telloIP           = '192.168.10.1';
    cfg.nonBlocking       = false;  % blokujace move* eliminuja odrzucanie kolejnego turn()

    %% ===================== STAN WSPOLNY =====================
    drone = [];
    cam = [];
    udp = [];
    isTracking = false;
    isFlying = false;
    hImg = [];
    faceDetector = vision.CascadeObjectDetector('FrontalFaceCART', ...
        'MinSize', [cfg.minFacePx cfg.minFacePx], ...
        'MaxSize', [cfg.maxFacePx cfg.maxFacePx], ...
        'MergeThreshold', cfg.mergeThreshold);

    batLevel = 0;
    heightM = 0;
    tiltDeg = 0;
    osdMsg = '';
    osdMsgUntil = 0;

    %% ===================== GUI =====================
    fig = figure('Name', 'DJI Tello - Sledzenie twarzy', 'NumberTitle', 'off', ...
        'MenuBar', 'none', 'ToolBar', 'none', 'Position', [100 100 920 580], ...
        'CloseRequestFcn', @onWindowClose, 'Color', [0.94 0.94 0.94]);

    uicontrol(fig, 'Style', 'pushbutton', 'String', '1. Polacz', 'Position', [20 510 130 40], 'Callback', @connectDrone);
    uicontrol(fig, 'Style', 'pushbutton', 'String', '2. Start', 'Position', [20 455 130 40], 'Callback', @takeoffDrone);
    uicontrol(fig, 'Style', 'pushbutton', 'String', '3. Laduj', 'Position', [20 400 130 40], 'Callback', @landDrone);
    btnTrack = uicontrol(fig, 'Style', 'pushbutton', 'String', '4. Kamera / Sledz', 'Position', [20 345 130 40], 'Callback', @toggleTracking);

    ax = axes('Parent', fig, 'Units', 'pixels', 'Position', [170 10 735 560]);
    axis(ax, 'off');
    title(ax, 'Podglad na zywo');

    %% ===================== CALLBACKI PRZYCISKOW =====================
    function onWindowClose(src, ~)
        isTracking = false;
        if ~isempty(drone) && isFlying
            safeLand();
        end
        cam = [];
        udp = [];
        drone = [];
        delete(src);
    end

    function connectDrone(~, ~)
        cam = [];
        udp = [];
        drone = [];
        try
            drone = ryze();
            cam = makeCamera();
            msgbox('Polaczono z dronem i kamera.', 'Sukces');
        catch ME
            errordlg(['Blad polaczenia: ' ME.message], 'Blad');
        end
    end

    function takeoffDrone(~, ~)
        if isempty(drone), return; end
        try
            takeoff(drone);
            isFlying = true;
            pause(0.5);

            % Wzniesienie na zadana wysokosc startowa (1.5 m)
            try
                hNow = readHeight(drone);
            catch
                hNow = 0;
            end
            if hNow >= 0.3 && hNow < cfg.takeoffHeightM
                climbM = cfg.takeoffHeightM - hNow;
            elseif hNow < 0.3
                climbM = max(0, cfg.takeoffHeightM - 0.85);
            else
                climbM = 0;
            end
            climbM = min(climbM, 1.2);

            if climbM >= 0.2
                climbM = round(climbM, 2);
                try
                    moveup(drone, 'Distance', climbM);
                catch
                    try moveup(drone, climbM); catch; end
                end
            end
        catch ME
            % Jesli dron jednak wystartowal mimo timeoutu - odczytaj stan
            try
                st = lower(string(drone.State));
                if st == "hovering" || st == "flying"
                    isFlying = true;
                end
            catch
            end
            errordlg(['Blad startu: ' ME.message], 'Blad');
        end
    end

    function landDrone(~, ~)
        isTracking = false;
        set(btnTrack, 'String', '4. Kamera / Sledz');
        if ~isempty(drone)
            safeLand();
        end
    end

    function toggleTracking(~, ~)
        if isempty(drone) || isempty(cam)
            errordlg('Najpierw polacz sie z dronem!', 'Blad');
            return;
        end
        if isTracking
            isTracking = false;
            set(btnTrack, 'String', '4. Kamera / Sledz');
            return;
        end
        isTracking = true;
        set(btnTrack, 'String', 'Zatrzymaj sledzenie');
        while isTracking && isvalid(fig)
            try
                runLoop();
            catch ME
                disp(['[BLAD] Petla przerwana: ' ME.message ' - uruchamiam ponownie']);
                pause(0.5);
            end
            if isTracking && isvalid(fig), pause(0.3); end
        end
        isTracking = false;
        if isvalid(fig), set(btnTrack, 'String', '4. Kamera / Sledz'); end
    end

    %% ===================== GLOWNA PETLA =====================
    function runLoop()
        frame = [];
        for tryNo = 1:2
            for k = 1:30
                frame = grabFrame();
                if ~isempty(frame), break; end
                pause(0.1);
            end
            if ~isempty(frame), break; end
            restartCamera();
        end
        if isempty(frame)
            errordlg('Kamera nie zwrocila obrazu.', 'Blad kamery');
            isTracking = false;
            return;
        end
        small = imresize(frame, cfg.scale);
        hImg = imshow(small, 'Parent', ax);
        [H, W, ~] = size(small);

        t0 = tic;
        frameN = 0;
        errCount = 0;
        lastErrMsg = -inf;
        faceBox = [];
        faceTime = -inf;
        hitCount = 0;
        prevMode = '';
        mode = 'PATROL';
        busyUntil = 0;
        settleUntil = 0;
        queue = {};
        pat = newPat();
        sharpHist = ones(1, 5) * 1e3;
        sharpMed = 1e3;
        wallSuspect = false;
        lastCrash = -inf;
        lastTele = -inf;
        lastBat = -inf;
        prevSig = [];
        lastNewT = 0;
        lastBanner = -inf;
        lastImg = small;
        fps = 0; fpsCount = 0; fpsTic = tic;
        r1 = round(H*0.2); r2 = round(H*0.8); c1 = round(W*0.2); c2 = round(W*0.8);
        lapK = [0 1 0; 1 -4 1; 0 1 0];

        while isTracking && isvalid(fig)
            try
                now_ = toc(t0);

                % 1) Klatka + wykrywanie zamrozenia ------------------------------
                frame = grabFrame();
                isNew = false;
                if ~isempty(frame)
                    sig = frame(1:8:end, 1:8:end, 1);
                    isNew = isempty(prevSig) || ~isequal(size(sig), size(prevSig)) || any(sig(:) ~= prevSig(:));
                    if isNew
                        prevSig = sig;
                        lastNewT = now_;
                    end
                end

                if now_ - lastNewT > cfg.freezeSec
                    osdMsg = 'OBRAZ ZAMARL - restart kamery'; osdMsgUntil = now_ + 5;
                    set(hImg, 'CData', insertText(lastImg, [5 5], 'OBRAZ ZAMARL - RESTART KAMERY...', ...
                        'FontSize', 14, 'BoxColor', 'red', 'TextColor', 'white'));
                    drawnow;
                    restartCamera();
                    prevSig = [];
                    lastNewT = toc(t0);
                    continue;
                end

                if ~isNew
                    if now_ - lastNewT > 1 && now_ - lastBanner > 0.5
                        lastBanner = now_;
                        set(hImg, 'CData', insertText(lastImg, [5 5], ...
                            sprintf('BRAK NOWEJ KLATKI (%.0f s)', now_ - lastNewT), ...
                            'FontSize', 14, 'BoxColor', 'red', 'TextColor', 'white'));
                    end
                    drawnow limitrate;
                    pause(0.003);
                    continue;
                end

                frameN = frameN + 1;
                small = imresize(frame, cfg.scale);
                gray = rgb2gray(small);

                % 2) Telemetria (rzadko) + auto-sync stanu lotu ------------------
                if now_ - lastTele > 0.4
                    lastTele = now_;
                    try
                        heightM = readHeight(drone);
                        ori = readOrientation(drone);
                        tiltDeg = max(abs(rad2deg(ori(cfg.tiltIdx))));
                    catch
                    end
                    if ~isFlying
                        try
                            st = lower(string(drone.State));
                            if st == "hovering" || st == "flying"
                                isFlying = true;
                            end
                        catch
                        end
                    end
                end
                if now_ - lastBat > 10
                    lastBat = now_;
                    try, batLevel = readBattery(drone); catch, end
                end

                % 3) Ocena sciany (wizja): mediana z 5 ostatnich klatek ----------
                roi = double(gray(r1:r2, c1:c2));
                lap = imfilter(roi, lapK, 'replicate');
                sharpHist = [sharpHist(2:end) var(lap(:))];
                sharpMed = median(sharpHist);
                wallSuspect = sharpMed < cfg.wallSharpMin;

                if cfg.crashDetect && isFlying && heightM > 0.3 && tiltDeg > cfg.tiltCrashDeg && (now_ - lastCrash) > 3
                    lastCrash = now_;
                    avoidWall('UDERZENIE');
                end

                % 4) Detekcja twarzy ---------------------------------------------
                if mod(frameN, cfg.detectEvery) == 0 || (now_ - faceTime) > cfg.faceFreshSec
                    bb = step(faceDetector, gray);
                    if ~isempty(bb)
                        [~, idx] = max(bb(:, 3));
                        hitCount = hitCount + 1;
                        % W trakcie aktywnego sledzenia (< faceFreshSec) bierzemy od razu.
                        % Po utracie twarzy (OCZEKIWANIE/PATROL) wymagamy confirmDetections kolejnych klatek,
                        % zeby pojedynczy blad tla NIE resetowal wejscia w PATROL!
                        if (now_ - faceTime) < cfg.faceFreshSec || hitCount >= cfg.confirmDetections
                            faceBox = double(bb(idx, :));
                            faceTime = now_;
                        end
                    else
                        hitCount = 0;
                    end
                end

                age = now_ - faceTime;
                if age < cfg.faceFreshSec
                    mode = 'SLEDZENIE';
                elseif age < cfg.lostGraceSec
                    mode = 'OCZEKIWANIE';
                else
                    mode = 'PATROL';
                end

                if ~strcmp(mode, prevMode)
                    if strcmp(mode, 'PATROL')
                        pat = newPat();
                    elseif strcmp(mode, 'SLEDZENIE')
                        pat = newPat();
                        if isFlying && now_ < busyUntil && isempty(queue) && rawStop()
                            busyUntil = now_;
                            settleUntil = now_ + 0.5;
                        end
                    end
                    prevMode = mode;
                end

                % 5) Rysowanie PRZED ruchem (zeby status PATROL bylo widac od razu)
                img = small;
                if ~isempty(faceBox) && age < cfg.lostGraceSec
                    if age < cfg.faceFreshSec, col = 'green'; else, col = 'yellow'; end
                    img = insertShape(img, 'Rectangle', faceBox, 'Color', col, 'LineWidth', 2);
                end
                fpsCount = fpsCount + 1;
                if toc(fpsTic) >= 1
                    fps = fpsCount / toc(fpsTic); fpsCount = 0; fpsTic = tic;
                end
                patInfo = '';
                if strcmp(mode, 'PATROL'), patInfo = sprintf(' | patrol: %s (%d)', pat.phase, pat.k); end
                txt = sprintf('%s | Bat: %d%% | H: %.2f m | FPS: %.0f\nOstrosc: %.0f | Tilt: %.0f%s%s', ...
                    mode, batLevel, heightM, fps, sharpMed, tiltDeg, patInfo, ...
                    ternary(wallSuspect, '  [SCIANA?]', ''));
                if now_ < osdMsgUntil, txt = sprintf('%s\n%s', txt, osdMsg); end
                img = insertText(img, [5 5], txt, 'FontSize', 12, 'BoxColor', 'black', ...
                    'TextColor', 'white', 'BoxOpacity', 0.6);
                lastImg = img;
                set(hImg, 'CData', img);
                drawnow limitrate;

                % 6) Sterowanie (po zakonczeniu poprzedniego ruchu i stabilizacji)
                if isFlying && now_ >= settleUntil
                    if ~isempty(queue)
                        c = queue{1}; queue(1) = [];
                        sendCmd(c.kind, c.val, c.busy);
                    else
                        switch mode
                            case 'SLEDZENIE'
                                if faceTime >= settleUntil
                                    trackFace();
                                end
                            case 'PATROL'
                                patrolStep();
                            otherwise
                                % OCZEKIWANIE: wisimy
                        end
                    end
                end
                errCount = 0;

            catch ME
                errCount = errCount + 1;
                if toc(t0) - lastErrMsg > 1
                    lastErrMsg = toc(t0);
                    disp(['[BLAD w petli] ' ME.message]);
                end
                if errCount > 30
                    error('Zbyt wiele kolejnych bledow petli: %s', ME.message);
                end
                pause(0.05);
            end
        end

        % ------------------ funkcje zagniezdzone petli ------------------
        function trackFace()
            cx = faceBox(1) + faceBox(3)/2;
            cy = faceBox(2) + faceBox(4)/2;
            errX = (cx - W/2) / W;
            errY = (H/2 - cy) / H;
            sizeErr = cfg.targetFaceFrac - faceBox(3)/W;

            nn = [abs(errX) / cfg.tolX, abs(errY) / cfg.tolY, abs(sizeErr) / cfg.tolSize];
            [~, order] = sort(nn, 'descend');
            sent = false;
            for ii = order
                if nn(ii) <= 1, break; end
                switch ii
                    case 1      % obrot proporcjonalny do bledu
                        ang = min(cfg.yawMaxDeg, max(cfg.yawMinDeg, abs(errX) * cfg.hFovDeg));
                        sgn = cfg.yawRightSign; if errX < 0, sgn = -sgn; end
                        sendCmd('turn', sgn * ang, turnBusy(ang));
                        sent = true;
                    case 2      % wysokosc
                        if errY > 0 && heightM < cfg.maxHeight
                            sendCmd('up', cfg.stepM, cfg.moveBusySec);
                            sent = true;
                        elseif errY < 0 && heightM > cfg.minHeight
                            sendCmd('down', cfg.stepM, cfg.moveBusySec);
                            sent = true;
                        end
                    case 3      % dystans
                        if sizeErr > 0
                            sendCmd('fwd', cfg.stepM, cfg.moveBusySec);
                        else
                            sendCmd('back', cfg.stepM, cfg.moveBusySec);
                        end
                        sent = true;
                end
                if sent, break; end
            end
        end

        function patrolStep()
            N = round(360 / cfg.scanStepDeg);
            switch pat.phase
                case 'scan'
                    if pat.k < N - 1
                        ok = sendCmd('turn', cfg.scanStepDeg, turnBusy(cfg.scanStepDeg));
                        if ok
                            pat.sharp(end+1) = sharpMed;
                            pat.k = pat.k + 1;
                        end
                    else
                        pat.sharp(end+1) = sharpMed;
                        [best, bi] = max(pat.sharp);
                        if best < cfg.wallSharpMin
                            osdMsg = 'PATROL: brak bezpiecznego kierunku'; osdMsgUntil = toc(t0) + 2;
                            pat = newPat();
                        else
                            tAng = (bi - N) * cfg.scanStepDeg;
                            tAng = mod(tAng + 180, 360) - 180;
                            pat.phase = 'fly';
                            pat.flyLeft = cfg.patrolFlySteps;
                            if abs(tAng) > 1
                                sendCmd('turn', tAng, turnBusy(tAng));
                            end
                        end
                    end
                case 'fly'
                    if pat.flyLeft <= 0
                        pat = newPat();
                    elseif wallSuspect
                        osdMsg = 'PATROL: sciana przed dronem - nowy skan'; osdMsgUntil = toc(t0) + 2;
                        pat = newPat();
                    else
                        ok = sendCmd('fwd', cfg.stepM, cfg.moveBusySec);
                        if ok
                            pat.flyLeft = pat.flyLeft - 1;
                        end
                    end
            end
        end

        function avoidWall(reason)
            sgn = 1; if rand < 0.5, sgn = -1; end
            ang = sgn * randi([90 150]);
            queue = { struct('kind', 'back', 'val', 0.3, 'busy', cfg.moveBusySec * 1.3), ...
                      struct('kind', 'turn', 'val', ang, 'busy', turnBusy(ang)) };
            pat = newPat();
            osdMsg = ['UNIK: ' reason]; osdMsgUntil = toc(t0) + 3;
        end

        function ok = sendCmd(kind, val, busySec)
            [ok, wasBlocking, errMsg] = execCmd(kind, val);
            nowAfter = toc(t0);
            if ~ok
                osdMsg = ['BLAD ' kind ': ' errMsg];
                osdMsgUntil = nowAfter + 3.5;
                lastNewT = nowAfter;
                busyUntil = nowAfter + 0.5;
                settleUntil = nowAfter + 0.8;
                return;
            end
            if wasBlocking
                lastNewT = nowAfter;
                busyUntil = nowAfter;
                if strcmp(kind, 'turn')
                    settleUntil = nowAfter + cfg.turnSettleSec;
                else
                    settleUntil = nowAfter + cfg.settleSec;
                end
            else
                busyUntil = nowAfter + busySec;
                settleUntil = busyUntil + cfg.settleSec;
            end
        end
    end

    %% ===================== POMOCNICZE =====================
    function p = newPat()
        p = struct('phase', 'scan', 'k', 0, 'sharp', [], 'flyLeft', 0);
    end

    function s = turnBusy(deg)
        s = cfg.turnBaseSec + abs(deg) / cfg.turnDegPerSec;
    end

    function c = makeCamera()
        try
            c = camera(drone, 'Resolution', '480x360');
        catch
            c = camera(drone);
        end
    end

    function ok = restartCamera()
        ok = false;
        for rk = 1:3
            try
                cam = [];
                pause(0.5);
                cam = makeCamera();
                ok = true;
                break;
            catch ME
                disp(['[OSTRZEZENIE] Restart kamery nieudany: ' ME.message]);
                pause(1);
            end
        end
    end

    function f = grabFrame()
        try
            f = snapshot(cam);
        catch
            f = [];
        end
    end

    function ok = rawStop()
        ok = false;
        if ~cfg.rawStop, return; end
        try
            if isempty(udp), udp = udpport('byte'); end
            write(udp, uint8('stop'), 'uint8', cfg.telloIP, 8889);
            ok = true;
        catch ME
            cfg.rawStop = false;
            disp(['[INFO] Surowe "stop" niedostepne (' ME.message ') - wylaczam.']);
        end
    end

    function safeLand()
        rawStop();
        pause(0.2);
        for lk = 1:3
            try
                land(drone);
                break;
            catch
                pause(0.7);
            end
        end
        isFlying = false;
    end

    function [ok, wasBlocking, errMsg] = execCmd(kind, val)
        ok = false;
        wasBlocking = true;
        errMsg = '';

        % 1) turn() w Ryze nie obsluguje 'WaitUntilDone' - zawsze blokujaco
        if strcmp(kind, 'turn')
            try
                turn(drone, deg2rad(val));
                ok = true;
            catch ME
                errMsg = ME.message;
                disp(['[OSTRZEZENIE] Komenda "turn" odrzucona: ' ME.message]);
            end
            return;
        end

        % 2) Komendy move*
        if cfg.nonBlocking
            try
                issueMove(kind, val, {'WaitUntilDone', false});
                ok = true;
                wasBlocking = false;
                return;
            catch ME
                if contains(lower(ME.message), {'waituntildone', 'argument', 'unrecognized', 'invalid', 'parameter'})
                    cfg.nonBlocking = false;
                    disp(['[INFO] Przelaczam move* na tryb blokujacy (' ME.message ')']);
                else
                    errMsg = ME.message;
                    disp(['[OSTRZEZENIE] Komenda "' kind '" odrzucona: ' ME.message]);
                    return;
                end
            end
        end

        % Tryb blokujacy (domyslny - brak kolizji z kolejnym turn)
        try
            issueMove(kind, val, {});
            ok = true;
        catch ME
            errMsg = ME.message;
            disp(['[OSTRZEZENIE] Komenda "' kind '" odrzucona: ' ME.message]);
        end
    end

    function issueMove(kind, val, opts)
        switch kind
            case 'fwd',  moveforward(drone, 'Distance', val, opts{:});
            case 'back', moveback(drone,    'Distance', val, opts{:});
            case 'up',   moveup(drone,      'Distance', val, opts{:});
            case 'down', movedown(drone,    'Distance', val, opts{:});
        end
    end

    function out = ternary(cond, a, b)
        if cond, out = a; else, out = b; end
    end
end