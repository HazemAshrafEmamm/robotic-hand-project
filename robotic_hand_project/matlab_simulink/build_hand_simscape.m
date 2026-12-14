%% build_hand_simscape.m
% Programmatically generates the Lecture 8 Simscape Multibody 5-DOF Robotic Hand
% Digital Twin model: robotic_hand_twin.slx
%
% Course: Helwan National University (HNU) — Robotic Systems Programming
% Alignment: Lecture 8 (World Frame, Mechanism Configuration, Solver Configuration,
%            Brick Solid, Cylindrical Solid, Rigid Transform, Revolute Joint,
%            Simulink-PS Converter with Provided Motion).
%
% Usage:
%   Run this script once in MATLAB R2026b to generate and save robotic_hand_twin.slx.

function build_hand_simscape()
    scriptDir = fileparts(mfilename('fullpath'));
    if isempty(scriptDir)
        scriptDir = pwd;
    end

    modelName = 'robotic_hand_twin';
    modelPath = fullfile(scriptDir, [modelName '.slx']);

    % Close existing model if open
    if bdIsLoaded(modelName)
        close_system(modelName, 0);
    end

    % Load required libraries
    load_system('simulink');
    load_system('sm_lib');
    load_system('nesl_utility');

    % Create new model
    new_system(modelName);
    open_system(modelName);

    % Configure solver for smooth Simscape Multibody simulation
    set_param(modelName, ...
        'SolverType', 'Variable-step', ...
        'Solver', 'ode15s', ...
        'StopTime', '10');

    %% 1. Environment Trio (Lecture 8 Standard)
    add_block('sm_lib/Frames and Transforms/World Frame', [modelName '/World'], ...
        'Position', [40, 220, 80, 260]);

    add_block('sm_lib/Utilities/Mechanism Configuration', [modelName '/Mechanism_Config'], ...
        'Position', [40, 130, 80, 170], ...
        'GravityVector', '[0 0 -9.80665]');

    add_block('nesl_utility/Solver Configuration', [modelName '/Solver_Config'], ...
        'Position', [40, 310, 85, 340]);

    % Connect Environment Trio to World Frame
    add_line(modelName, 'Mechanism_Config/RConn1', 'World/RConn1', 'autorouting', 'on');
    add_line(modelName, 'Solver_Config/RConn1', 'World/RConn1', 'autorouting', 'on');

    %% 2. Wrist Base (Cylindrical Solid) + Palm Chassis (Brick Solid)
    % Wrist cylinder: radius 0.025 m, length 0.04 m (Z from -0.02 to +0.02)
    add_block('sm_lib/Body Elements/Cylindrical Solid', [modelName '/Wrist_Base'], ...
        'Position', [180, 130, 230, 170], ...
        'CylinderRadius', '0.025', ...
        'CylinderLength', '0.04', ...
        'GraphicDiffuseColor', '[0.25 0.28 0.32]');
    add_line(modelName, 'World/RConn1', 'Wrist_Base/RConn1', 'autorouting', 'on');

    % Transform from Wrist top (z = 0.02) to Palm center (z = 0.02 + 0.045 = 0.065)
    add_block('sm_lib/Frames and Transforms/Rigid Transform', [modelName '/TF_Wrist_To_Palm'], ...
        'Position', [180, 220, 230, 260], ...
        'TranslationMethod', 'Cartesian', ...
        'TranslationCartesianOffset', '[0 0 0.065]');
    add_line(modelName, 'World/RConn1', 'TF_Wrist_To_Palm/LConn1', 'autorouting', 'on');

    % Palm Brick Solid: width X = 0.085 m, thickness Y = 0.020 m, height Z = 0.090 m
    add_block('sm_lib/Body Elements/Brick Solid', [modelName '/Palm_Chassis'], ...
        'Position', [300, 130, 350, 170], ...
        'BrickDimensions', '[0.085 0.020 0.090]', ...
        'GraphicDiffuseColor', '[0.18 0.45 0.65]');
    add_line(modelName, 'TF_Wrist_To_Palm/RConn1', 'Palm_Chassis/RConn1', 'autorouting', 'on');

    %% 3. Five Articulated Fingers (Thumb, Index, Middle, Ring, Pinky)
    % Each finger has:
    %   TF_Palm_To_<Finger> -> Revolute Joint (B -> F) -> TF_<Finger>_Link -> Brick Solid
    %   Driven by: Constant (logical angle 15..165 deg) -> Bias (-15) -> Gain (0.6 -> 0..90 deg)
    %              -> Simulink-PS Converter (deg, 2nd-order input filtering) -> Joint q port
    %
    % Palm top edge is at Z = +0.045 m relative to Palm center.
    % Finger flexion rotates around the joint Z-axis (aligned with Palm X-axis via rotation).

    fingerNames  = {'Thumb', 'Index', 'Middle', 'Ring', 'Pinky'};
    % [x_offset, y_offset, z_offset] relative to Palm center (meters)
    knucklePos   = { ...
        '[-0.045 0.000 -0.005]', ... % Thumb (left side of palm)
        '[-0.032 0.000  0.047]', ... % Index
        '[-0.010 0.000  0.049]', ... % Middle
        '[ 0.012 0.000  0.047]', ... % Ring
        '[ 0.033 0.000  0.043]'  ... % Pinky
    };
    % Rotate joint frame so Revolute Joint Z-axis points along Palm +X (for 4 fingers)
    % or angled for Thumb opposition.
    rotAxes      = { ...
        '[0 1 0]', ... % Thumb rotates inward across palm
        '[0 1 0]', ... % Index curls forward (+Y)
        '[0 1 0]', ... % Middle curls forward
        '[0 1 0]', ... % Ring curls forward
        '[0 1 0]'  ... % Pinky curls forward
    };
    rotAnglesDeg = {'90', '90', '90', '90', '90'};
    fingerLens   = [0.055, 0.072, 0.080, 0.074, 0.060]; % meters
    fingerWidths = [0.016, 0.014, 0.014, 0.014, 0.012]; % meters
    fingerColors = { ...
        '[0.90 0.45 0.15]', ... % Thumb (Orange)
        '[0.20 0.72 0.45]', ... % Index (Green)
        '[0.95 0.75 0.15]', ... % Middle (Gold)
        '[0.65 0.35 0.80]', ... % Ring (Purple)
        '[0.85 0.25 0.35]'  ... % Pinky (Crimson)
    };

    for i = 1:5
        fname = fingerNames{i};
        yBase = 60 + (i - 1) * 145;

        % 3a. Rigid Transform from Palm center to Knuckle (Joint Base B)
        tfKnuckle = [modelName '/TF_Palm_To_' fname];
        add_block('sm_lib/Frames and Transforms/Rigid Transform', tfKnuckle, ...
            'Position', [420, yBase, 470, yBase + 40], ...
            'TranslationMethod', 'Cartesian', ...
            'TranslationCartesianOffset', knucklePos{i}, ...
            'RotationMethod', 'StandardAxis', ...
            'RotationStandardAxis', '+Y', ...
            'RotationAngle', rotAnglesDeg{i}, ...
            'RotationAngleUnits', 'deg');
        add_line(modelName, 'TF_Wrist_To_Palm/RConn1', ['TF_Palm_To_' fname '/LConn1'], 'autorouting', 'on');

        % 3b. Revolute Joint (B -> F, Provided Motion)
        jName = ['Joint_' fname];
        jPath = [modelName '/' jName];
        add_block('sm_lib/Joints/Revolute Joint', jPath, ...
            'Position', [540, yBase, 590, yBase + 50], ...
            'TorqueActuationMode', 'ComputedTorque', ...
            'MotionActuationMode', 'InputMotion');
        add_line(modelName, ['TF_Palm_To_' fname '/RConn1'], [jName '/LConn1'], 'autorouting', 'on');

        % 3c. Rigid Transform from Joint Follower (F) to Finger Center
        % Because the joint frame was rotated +90 deg about Y, local -X is global +Z (upward)
        L = fingerLens(i);
        W = fingerWidths(i);
        tfLink = [modelName '/TF_' fname '_Link'];
        add_block('sm_lib/Frames and Transforms/Rigid Transform', tfLink, ...
            'Position', [660, yBase, 710, yBase + 40], ...
            'TranslationMethod', 'Cartesian', ...
            'TranslationCartesianOffset', sprintf('[%.4f 0 0]', -L / 2));
        add_line(modelName, [jName '/RConn1'], ['TF_' fname '_Link/LConn1'], 'autorouting', 'on');

        % 3d. Finger Brick Solid
        solidPath = [modelName '/Finger_' fname];
        add_block('sm_lib/Body Elements/Brick Solid', solidPath, ...
            'Position', [770, yBase, 820, yBase + 40], ...
            'BrickDimensions', sprintf('[%.4f %.4f %.4f]', L, 0.014, W), ...
            'GraphicDiffuseColor', fingerColors{i});
        add_line(modelName, ['TF_' fname '_Link/RConn1'], ['Finger_' fname '/RConn1'], 'autorouting', 'on');

        % 3e. Actuation Chain: Constant (15..165 deg) -> Bias (-15) -> Gain (0.6) -> Simulink-PS -> Joint
        cName = [fname '_Angle_Deg'];
        add_block('simulink/Sources/Constant', [modelName '/' cName], ...
            'Position', [360, yBase + 65, 400, yBase + 95], ...
            'Value', '15');

        bName = [fname '_ZeroBias'];
        add_block('simulink/Math Operations/Bias', [modelName '/' bName], ...
            'Position', [425, yBase + 65, 460, yBase + 95], ...
            'Bias', '-15');

        gName = [fname '_ScaleGain'];
        add_block('simulink/Math Operations/Gain', [modelName '/' gName], ...
            'Position', [480, yBase + 65, 515, yBase + 95], ...
            'Gain', '0.6'); % Maps 0..150 logical travel -> 0..90 deg visual flexion

        psName = ['S2PS_' fname];
        add_block('nesl_utility/Simulink-PS Converter', [modelName '/' psName], ...
            'Position', [540, yBase + 65, 580, yBase + 95], ...
            'Unit', 'deg', ...
            'FilteringAndDerivatives', 'filter', ...
            'SimscapeFilterOrder', '2', ...
            'InputFilterTimeConstant', '0.02');

        add_line(modelName, [cName '/1'], [bName '/1'], 'autorouting', 'on');
        add_line(modelName, [bName '/1'], [gName '/1'], 'autorouting', 'on');
        add_line(modelName, [gName '/1'], [psName '/1'], 'autorouting', 'on');
        add_line(modelName, [psName '/RConn1'], [jName '/LConn2'], 'autorouting', 'on');
    end

    %% 4. Save Model
    save_system(modelName, modelPath);
    fprintf('[SUCCESS] Generated Simscape Multibody model: %s\n', modelPath);
    fprintf('          Run sim(''%s'') or open it in MATLAB to view 3D Mechanics Explorer.\n', modelName);
end
