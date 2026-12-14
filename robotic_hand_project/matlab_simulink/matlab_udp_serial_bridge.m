%% matlab_udp_serial_bridge.m
% Stage 2: Real-Time UDP Receiver, Low-Pass Filter, Safety Clamping,
%          3D Digital Twin Updater, and Arduino USB Serial Bridge.
%
% Pipeline:
%   Python (OpenCV + MediaPipe) --UDP:5005--> MATLAB/Simulink --Serial:115200--> Arduino Uno
%
% Course: Helwan National University (HNU) — Robotic Systems Programming
% Press Ctrl+C in the MATLAB Command Window (or close the 3D Twin window) to stop cleanly.

function matlab_udp_serial_bridge()
    %% ========================================================================
    % User Configuration (Edit as needed)
    % =========================================================================
    UDP_PORT          = 5005;       % Must match hand_tracker_udp.py
    ENABLE_ARDUINO    = true;      % Set true when Arduino Uno is plugged in; false for dry-run
    ARDUINO_PORT      = "";         % Leave "" to auto-detect /dev/cu.usbmodem* or /dev/cu.usbserial*
    BAUD_RATE         = 115200;     % Must match hand_v2.ino

    ALPHA             = 0.25;       % EMA Low-Pass Filter factor (0 < ALPHA <= 1; lower = smoother)
    MIN_ANGLE         = 15;         % Mechanical safety lower bound (Open)
    MAX_ANGLE         = 165;        % Mechanical safety upper bound (Closed)
    TX_RATE_HZ        = 25;         % Paced Serial TX rate (20-30 Hz per Lecture 4 Rule 3)

    USE_SIMSCAPE_LIVE = false;      % Set true to also push live angles into robotic_hand_twin.slx

    %% ========================================================================
    % Initialize Resources & Graceful Shutdown Handler
    % =========================================================================
    u = [];
    s = [];
    modelName = 'robotic_hand_twin';
    simRunning = false;

    cleanupObj = onCleanup(@() cleanupResources());

    % 1. Open UDP Port
    fprintf('[INFO] Binding UDP receiver on local port %d...\n', UDP_PORT);
    u = udpport("datagram", "IPV4", "LocalPort", UDP_PORT);

    % 2. Open Arduino Serial Port (if enabled)
    if ENABLE_ARDUINO
        if strlength(ARDUINO_PORT) == 0
            ARDUINO_PORT = autoDetectArduinoPort();
        end
        if strlength(ARDUINO_PORT) == 0
            error(['No Arduino serial port found (/dev/cu.usbmodem* or /dev/cu.usbserial*). ' ...
                   'Plug in the Arduino or set ENABLE_ARDUINO = false for dry-run mode.']);
        end
        fprintf('[INFO] Connecting to Arduino on %s at %d baud...\n', ARDUINO_PORT, BAUD_RATE);
        s = serialport(ARDUINO_PORT, BAUD_RATE);
        configureTerminator(s, "LF");
        pause(2.0); % Allow Arduino Uno bootloader auto-reset to finish
        flush(s);
        fprintf('[INFO] Arduino serial connection ready.\n');
    else
        fprintf('[INFO] Dry-run mode (ENABLE_ARDUINO = false). Serial transmission disabled.\n');
    end

    % 3. Optional Live Simscape Multibody Connection
    if USE_SIMSCAPE_LIVE
        if ~bdIsLoaded(modelName)
            load_system(modelName);
        end
        set_param(modelName, 'StopTime', 'inf', 'EnablePacing', 'on', 'PacingRate', '1');
        set_param(modelName, 'SimulationCommand', 'start');
        simRunning = true;
        fprintf('[INFO] Live Simscape Multibody model (%s) started.\n', modelName);
    end

    % 4. Initialize Fast Real-Time 3D Digital Twin Figure
    twin = initDigitalTwinFigure();

    %% ========================================================================
    % Main Real-Time Loop
    % =========================================================================
    filteredAngles = repmat(MIN_ANGLE, 1, 5);
    safeAngles     = repmat(MIN_ANGLE, 1, 5);
    txInterval     = 1.0 / TX_RATE_HZ;
    lastTxTime     = tic;
    packetCount    = 0;

    fprintf('[RUNNING] Waiting for UDP packets from Python (hand_tracker_udp.py)...\n');
    fprintf('          Press Ctrl+C or close the 3D Digital Twin window to stop.\n');

    while ishandle(twin.fig)
        % --- A. Non-blocking UDP Read (drain queue to always use freshest frame) ---
        if u.NumDatagramsAvailable > 0
            latestData = "";
            while u.NumDatagramsAvailable > 0
                dg = read(u, 1, "string");
                latestData = strtrim(dg.Data);
            end

            % Parse "a1,a2,a3,a4,a5"
            parts = str2double(split(latestData, ","));
            if numel(parts) == 5 && all(~isnan(parts))
                rawAngles = parts(:)';
                % --- B. Exponential Moving Average (EMA) Low-Pass Filter ---
                filteredAngles = ALPHA * rawAngles + (1 - ALPHA) * filteredAngles;
                % --- C. Mechanical Safety Clamping [15, 165] ---
                safeAngles = min(max(round(filteredAngles), MIN_ANGLE), MAX_ANGLE);
                packetCount = packetCount + 1;
            end
        end

        % --- D. Paced Update & Serial Transmission (25 Hz) ---
        if toc(lastTxTime) >= txInterval
            lastTxTime = tic;

            % Format packet for Arduino firmware: <a1,a2,a3,a4,a5>
            packetStr = sprintf('<%d,%d,%d,%d,%d>', safeAngles);

            if ENABLE_ARDUINO && ~isempty(s)
                writeline(s, packetStr);
            end

            % Update optional live Simscape Multibody model
            if simRunning
                updateSimscapeAngles(modelName, safeAngles);
            end

            % Update real-time 3D Digital Twin figure
            updateDigitalTwinFigure(twin, safeAngles, packetStr, packetCount, ENABLE_ARDUINO);
            drawnow limitrate;
        else
            pause(0.002);
        end
    end

    %% ========================================================================
    % Nested Cleanup Handler (Guaranteed execution on Ctrl+C or window close)
    % =========================================================================
    function cleanupResources()
        fprintf('\n[INFO] Shutting down MATLAB bridge cleanly...\n');
        if simRunning && bdIsLoaded(modelName)
            try
                set_param(modelName, 'SimulationCommand', 'stop');
            catch
            end
        end
        if ~isempty(s)
            try
                % Return physical hand to safe Open Palm before closing
                writeline(s, '<15,15,15,15,15>');
                pause(0.1);
                clear s;
                fprintf('[INFO] Serial port closed.\n');
            catch
            end
        end
        if ~isempty(u)
            try
                clear u;
                fprintf('[INFO] UDP port %d released.\n', UDP_PORT);
            catch
            end
        end
    end
end

%% ============================================================================
% Helper Functions
% =============================================================================
function port = autoDetectArduinoPort()
    port = "";
    ports = serialportlist("available");
    for i = 1:numel(ports)
        p = ports(i);
        if contains(p, "usbmodem") || contains(p, "usbserial") || contains(p, "COM")
            port = p;
            return;
        end
    end
end

function updateSimscapeAngles(modelName, angles)
    names = {'Thumb_Angle_Deg', 'Index_Angle_Deg', 'Middle_Angle_Deg', 'Ring_Angle_Deg', 'Pinky_Angle_Deg'};
    for i = 1:5
        set_param([modelName '/' names{i}], 'Value', num2str(angles(i)));
    end
end

function twin = initDigitalTwinFigure()
    twin.fig = figure('Name', '5-DOF Robotic Hand — Real-Time 3D Digital Twin', ...
        'NumberTitle', 'off', 'Color', [0.11 0.12 0.15], 'Position', [100 100 760 620]);
    twin.ax = axes('Parent', twin.fig, 'Color', [0.14 0.15 0.19], ...
        'XColor', [0.7 0.7 0.7], 'YColor', [0.7 0.7 0.7], 'ZColor', [0.7 0.7 0.7]);
    hold(twin.ax, 'on');
    grid(twin.ax, 'on');
    axis(twin.ax, 'equal');
    xlim(twin.ax, [-0.10 0.10]);
    ylim(twin.ax, [-0.10 0.10]);
    zlim(twin.ax, [-0.03 0.22]);
    xlabel(twin.ax, 'X (m)'); ylabel(twin.ax, 'Y (m)'); zlabel(twin.ax, 'Z (m)');
    view(twin.ax, -20, 15);

    % Draw Wrist & Palm (Static Base)
    plot3(twin.ax, [0 0], [0 0], [-0.02 0.02], 'Color', [0.45 0.48 0.55], 'LineWidth', 14);
    palmX = [-0.042 0.042 0.042 -0.042 -0.042];
    palmY = [0 0 0 0 0];
    palmZ = [0.020 0.020 0.110 0.110 0.020];
    patch(twin.ax, palmX, palmY, palmZ, [0.18 0.45 0.65], 'FaceAlpha', 0.85, 'EdgeColor', 'w');

    % Finger base positions (knuckles) & lengths matching build_hand_simscape.m
    twin.knuckles = [ ...
        -0.045, 0.000, 0.060; ... % Thumb
        -0.032, 0.000, 0.112; ... % Index
        -0.010, 0.000, 0.114; ... % Middle
         0.012, 0.000, 0.112; ... % Ring
         0.033, 0.000, 0.108  ... % Pinky
    ];
    twin.lengths = [0.055, 0.072, 0.080, 0.074, 0.060];
    colors = [ ...
        0.90 0.45 0.15; ... % Thumb
        0.20 0.72 0.45; ... % Index
        0.95 0.75 0.15; ... % Middle
        0.65 0.35 0.80; ... % Ring
        0.85 0.25 0.35  ... % Pinky
    ];

    twin.lines = gobjects(1, 5);
    twin.tips  = gobjects(1, 5);
    for i = 1:5
        k = twin.knuckles(i, :);
        L = twin.lengths(i);
        twin.lines(i) = plot3(twin.ax, [k(1) k(1)], [k(2) k(2)], [k(3) k(3) + L], ...
            'Color', colors(i, :), 'LineWidth', 7);
        twin.tips(i) = plot3(twin.ax, k(1), k(2), k(3) + L, 'o', ...
            'MarkerFaceColor', colors(i, :), 'MarkerEdgeColor', 'w', 'MarkerSize', 8);
    end

    twin.titleHandle = title(twin.ax, 'Waiting for UDP packets...', 'Color', 'w', 'FontSize', 12);
end

function updateDigitalTwinFigure(twin, angles, packetStr, packetCount, arduinoEnabled)
    for i = 1:5
        k = twin.knuckles(i, :);
        L = twin.lengths(i);
        % Map logical angle [15, 165] -> flexion [0, 90] deg
        theta = deg2rad((angles(i) - 15) * 0.6);

        if i == 1
            % Thumb flexes inward (+X) and toward viewer (-Y)
            tipX = k(1) + L * sin(theta) * 0.65;
            tipY = k(2) - L * sin(theta) * 0.75;
            tipZ = k(3) + L * cos(theta);
        else
            % 4 Fingers curl toward viewer (-Y)
            tipX = k(1);
            tipY = k(2) - L * sin(theta);
            tipZ = k(3) + L * cos(theta);
        end

        set(twin.lines(i), 'XData', [k(1) tipX], 'YData', [k(2) tipY], 'ZData', [k(3) tipZ]);
        set(twin.tips(i),  'XData', tipX,        'YData', tipY,        'ZData', tipZ);
    end

    modeStr = "DRY-RUN";
    if arduinoEnabled
        modeStr = "ARDUINO LIVE";
    end
    set(twin.titleHandle, 'String', sprintf('[%s] Serial: %s | UDP Pkts: %d', modeStr, packetStr, packetCount));
end
