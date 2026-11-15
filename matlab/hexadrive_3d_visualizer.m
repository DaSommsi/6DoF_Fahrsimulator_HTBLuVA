%% HEXADRIVE 6DoF Stewart Platform - Live 3D Visualizer & Home Test Suite
% Author: HTBLuVA Salzburg HEXADRIVE Team
% Description:
%   Visualizes the exact 6DoF Stewart Platform geometry in 3D:
%   - Mode 1 (LIVE UDP): Receives real-time JSON telemetry from Python controller on UDP port 4124
%                        (works with real F1 24 or with the built-in Mock F1-24 Race Generator).
%   - Mode 2 (STANDALONE): Simulates realistic F1 braking, cornering, and curb heave directly in MATLAB
%                          if no Python UDP stream arrives within 2 seconds.

clear; clc; close all;

%% 1. EXACT HTBLuVA STEWART PLATFORM GEOMETRY (cm & deg)
BASE_SERVOS_CM = [ ...
     23.0, -38.7, 0.0;  % Servo 1 (Right Rear)
     45.0,   0.0, 0.0;  % Servo 2 (Right Mid)
     23.0,  38.7, 0.0;  % Servo 3 (Right Front)
    -23.0,  38.7, 0.0;  % Servo 4 (Left Front)
    -45.0,   0.0, 0.0;  % Servo 5 (Left Mid)
    -23.0, -38.7, 0.0   % Servo 6 (Left Rear)
];

PLAT_JOINTS_CM = [ ...
     15.0, -56.8, 0.0;
     54.5,  22.2, 0.0;
     40.0,  34.7, 0.0;
    -40.0,  34.7, 0.0;
    -54.5,  22.2, 0.0;
    -15.0, -56.8, 0.0
];

PLAT_OFFSET_CM = [0.0, 0.0, 70.0];
SERVO_ARM_CM   = 37.5;
ROD_LEN_CM     = 72.0;
SERVO_BETA_DEG = [30, 90, 150, 210, 270, 330];
ODD_FLAGS      = [1, 0, 1, 0, 1, 0];

UDP_MIRROR_PORT = 4124;

%% 2. TRY OPENING UDP PORT 4124 FOR LIVE TELEMETRY FROM PYTHON
udpReceiver = [];
liveUdpAvailable = false;
try
    udpReceiver = udpport("datagram", "IPV4", "LocalPort", UDP_MIRROR_PORT);
    liveUdpAvailable = true;
    fprintf("[HEXADRIVE MATLAB] Lausche auf Python Mirror UDP Port %d...\n", UDP_MIRROR_PORT);
catch err
    fprintf("[HEXADRIVE MATLAB] UDPPort nicht verfuegbar (%s) -> Starte Demo-Simulation.\n", err.message);
end

%% 3. FIGURE SETUP
fig = figure("Name", "HEXADRIVE 6DoF Live 3D Platform Visualizer", ...
    "Color", [0.04 0.06 0.10], "Position", [120 80 960 680]);
ax = axes("Parent", fig, "Color", [0.05 0.08 0.14], ...
    "XColor", [0.7 0.75 0.85], "YColor", [0.7 0.75 0.85], "ZColor", [0.7 0.75 0.85]);
grid(ax, "on");
hold(ax, "on");
axis(ax, "equal");
xlim(ax, [-85 85]);
ylim(ax, [-85 85]);
zlim(ax, [-5 110]);
view(ax, 38, 22);
xlabel(ax, "Sway X [cm]");
ylabel(ax, "Surge Y [cm]");
zlabel(ax, "Heave Z [cm]");

% Static base hexagon
basePoly = [BASE_SERVOS_CM; BASE_SERVOS_CM(1,:)];
plot3(ax, basePoly(:,1), basePoly(:,2), basePoly(:,3), "-o", ...
    "Color", [0.45 0.55 0.65], "LineWidth", 2, "MarkerFaceColor", [0.45 0.55 0.65]);

% Preallocate animated handles
topPlateHandle = plot3(ax, nan(7,1), nan(7,1), nan(7,1), "-o", ...
    "Color", [0.94 0.27 0.27], "LineWidth", 3, "MarkerFaceColor", [0.94 0.27 0.27]);
noseArrowHandle = quiver3(ax, 0, 0, 70, 0, 28, 0, "Color", [0.06 0.73 0.51], "LineWidth", 3, "MaxHeadSize", 0.5);

armHandles = gobjects(6,1);
rodHandles = gobjects(6,1);
for k = 1:6
    armHandles(k) = plot3(ax, [0 0], [0 0], [0 0], "-", "Color", [0.22 0.74 0.97], "LineWidth", 3.5);
    rodHandles(k) = plot3(ax, [0 0], [0 0], [0 0], "-", "Color", [0.96 0.62 0.04], "LineWidth", 2.5);
end

titleHandle = title(ax, "HEXADRIVE 6DoF - Warte auf Daten...", "Color", [0.95 0.97 1.0], "FontSize", 12);

%% 4. REAL-TIME ANIMATION LOOP
tStart = tic;
lastPacketTime = tic;
surgeCm = 0; swayCm = 0; heaveCm = 0;
rollDeg = 0; pitchDeg = 0; yawDeg = 0;
anglesRad = ones(1,6) * 0.10;
modeLabel = "STANDALONE F1 DEMO";

while ishandle(fig)
    gotLivePacket = false;

    if liveUdpAvailable && udpReceiver.NumDatagramsAvailable > 0
        % Drain queued datagrams to always show freshest 60Hz pose frame
        dgrams = read(udpReceiver, udpReceiver.NumDatagramsAvailable, "uint8");
        latestBytes = dgrams(end).Data;
        try
            pkt = jsondecode(char(latestBytes));
            surgeCm   = double(pkt.surgeCm);
            swayCm    = double(pkt.swayCm);
            heaveCm   = double(pkt.heaveCm);
            rollDeg   = double(pkt.rollDeg);
            pitchDeg  = double(pkt.pitchDeg);
            yawDeg    = double(pkt.yawDeg);
            anglesRad = reshape(double(pkt.anglesRad), 1, 6);
            gotLivePacket = true;
            lastPacketTime = tic;
            modeLabel = sprintf("LIVE UDP PORT %d (LAP %d)", UDP_MIRROR_PORT, pkt.lapNum);
        catch
        end
    end

    if ~gotLivePacket && toc(lastPacketTime) > 1.5
        t = toc(tStart);
        modeLabel = "STANDALONE F1 DEMO (Kein Python UDP aktiv)";
        gLong = 1.4 * sin(t * 1.4) - 0.5 * cos(t * 2.8);
        gLat  = 1.6 * sin(t * 0.9);
        gVert = 0.25 * sin(t * 7.0);

        surgeCm  = max(-9, min(9, -gLong * 5.0));
        swayCm   = max(-9, min(9, -gLat * 4.5));
        heaveCm  = max(-8, min(8, gVert * 6.0));
        pitchDeg = max(-22, min(22, -gLong * 10.0));
        rollDeg  = max(-22, min(22, gLat * 10.0));
        yawDeg   = max(-22, min(22, 6.0 * sin(t * 0.9)));

        [anglesRad, ~] = computeInverseKinematics( ...
            swayCm, surgeCm, heaveCm, rollDeg, pitchDeg, yawDeg, ...
            BASE_SERVOS_CM, PLAT_JOINTS_CM, PLAT_OFFSET_CM, SERVO_ARM_CM, ROD_LEN_CM, SERVO_BETA_DEG, ODD_FLAGS);
    end

    % Compute 3D points of Top Plate and Servo Arms
    R = buildRotationMatrix(deg2rad(rollDeg), deg2rad(pitchDeg), deg2rad(yawDeg));
    plat3D = zeros(6,3);
    horn3D = zeros(6,3);

    for i = 1:6
        pLocal = [PLAT_JOINTS_CM(i,1); PLAT_JOINTS_CM(i,2); 0];
        pWorld = PLAT_OFFSET_CM' + [swayCm; surgeCm; heaveCm] + R * pLocal;
        plat3D(i,:) = pWorld';

        beta = deg2rad(SERVO_BETA_DEG(i)) + ODD_FLAGS(i) * pi;
        alpha = anglesRad(i);
        horn3D(i,:) = BASE_SERVOS_CM(i,:) + [ ...
            SERVO_ARM_CM * cos(alpha) * cos(beta), ...
            SERVO_ARM_CM * cos(alpha) * sin(beta), ...
            SERVO_ARM_CM * sin(alpha) ...
        ];

        set(armHandles(i), "XData", [BASE_SERVOS_CM(i,1) horn3D(i,1)], ...
                           "YData", [BASE_SERVOS_CM(i,2) horn3D(i,2)], ...
                           "ZData", [BASE_SERVOS_CM(i,3) horn3D(i,3)]);
        set(rodHandles(i), "XData", [horn3D(i,1) plat3D(i,1)], ...
                           "YData", [horn3D(i,2) plat3D(i,2)], ...
                           "ZData", [horn3D(i,3) plat3D(i,3)]);
    end

    topLoop = [plat3D; plat3D(1,:)];
    set(topPlateHandle, "XData", topLoop(:,1), "YData", topLoop(:,2), "ZData", topLoop(:,3));

    cTop = mean(plat3D, 1);
    noseVec = R * [0; 26; 0];
    set(noseArrowHandle, "XData", cTop(1), "YData", cTop(2), "ZData", cTop(3), ...
                         "UData", noseVec(1), "VData", noseVec(2), "WData", noseVec(3));

    set(titleHandle, "String", sprintf("%s | P:%+.1f° R:%+.1f° Y:%+.1f° | H:%+.1fcm", ...
        modeLabel, pitchDeg, rollDeg, yawDeg, heaveCm));

    drawnow limitrate;
    pause(0.02);
end

if ~isempty(udpReceiver)
    clear udpReceiver;
end

%% HELPER FUNCTIONS
function R = buildRotationMatrix(rollRad, pitchRad, yawRad)
    cy = cos(yawRad); sy = sin(yawRad);
    cp = cos(pitchRad); sp = sin(pitchRad);
    cr = cos(rollRad); sr = sin(rollRad);
    R = [ ...
        cy*cr - sy*sp*sr, -sy*cp, cy*sr + sy*sp*cp; ...
        sy*cr + cy*sp*sr,  cy*cp, sy*sr - cy*sp*cr; ...
        -cp*sr,            sp,    cp*cr ...
    ];
end

function [anglesRad, platPts] = computeInverseKinematics( ...
    tx, ty, tz, rollDeg, pitchDeg, yawDeg, basePts, jointPts, offsetCm, armLen, rodLen, betaDeg, oddFlags)
    R = buildRotationMatrix(deg2rad(rollDeg), deg2rad(pitchDeg), deg2rad(yawDeg));
    anglesRad = zeros(1,6);
    platPts   = zeros(6,3);
    rodArmDiff = rodLen^2 - armLen^2;

    for i = 1:6
        pWorld = offsetCm' + [tx; ty; tz] + R * [jointPts(i,1); jointPts(i,2); 0];
        platPts(i,:) = pWorld';
        d = pWorld' - basePts(i,:);
        segSq = sum(d.^2);
        beta = deg2rad(betaDeg(i)) + oddFlags(i) * pi;
        ax = 2 * armLen * d(3);
        ay = 2 * armLen * (cos(beta) * d(1) + sin(beta) * d(2));
        r = hypot(ax, ay);
        if r < 1e-4
            anglesRad(i) = 0.1;
        else
            ratio = max(-1.0, min(1.0, (segSq - rodArmDiff) / r));
            anglesRad(i) = max(-0.90, min(1.50, asin(ratio) - atan2(ay, ax)));
        end
    end
end
