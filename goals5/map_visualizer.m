% map_visualizer.m -- Goals 3/4/5: downloads the robot's map from the Raspberry Pi
% and draws it, refreshing every second.
%
% Based on the provided data_visualizer.m: same websave + readmatrix loop,
% but the data is the map CSV written by RobotMap.py on the Pi.
%
% BEFORE RUNNING
%   1. Start main_navigation.py on the Pi. It creates map_data.csv AND
%      runs its own HTTP server on port 8000 (do NOT also run
%      "python3 -m http.server"; if you did, stop it: pkill -f http.server).
%   2. Put the Pi's IP address below (run `hostname -I` on the Pi).
%      The laptop and the Pi must be on the same network.
%
% CONTROLLING THE ROBOT FROM THIS WINDOW
%   Buttons at the bottom, or the keyboard (click on the figure first):
%       Up arrow = Forward    Left arrow = Left    Right arrow = Right
%       "a" key or AUTO-EXPLORE button = the robot explores the whole map by itself
%       "s" key or STOP button         = stop auto-explore (after its current move)
%       Exit button (or the "e" key)   = shut the robot program down
%   The robot refuses a new command while it is still moving ("busy").
%   Typing commands in the Pi's terminal still works too.
%
% CSV columns (one row per node):   R X Y N NE E SE S SW W NW H
%   R = 1 if the robot is at that node      X,Y = grid position (1 step = 50 cm)
%   N..NW = state of each connection:
%       0 unknown (black)   1 unconnected (light gray)   2 unexplored (blue)
%       3 connected (green) 4 dead end (red)   5 blocked (magenta, Goals 5)
%   H = robot heading 0..7 (0 = N, 1 = NE, 2 = E, ...), used on the R = 1 row

clc; clear; close all;

% ---------- EDIT THESE ----------
piIP     = "192.168.137.170";
port     = 8000;
fileName = "map_data.csv";

url     = "http://" + piIP + ":" + port + "/" + fileName;
cmdBase = "http://" + piIP + ":" + port + "/cmd?c=";

% Direction order matches the CSV columns: N NE E SE S SW W NW
dirX = [ 0  1  1  1  0 -1 -1 -1];
dirY = [ 1  1  0 -1 -1 -1  0  1];

% Colors for states 0..5 (row 1 = state 0)
stateColors = [ 0.00 0.00 0.00;    % 0 unknown     black
                0.80 0.80 0.80;    % 1 unconnected light gray
                0.00 0.25 1.00;    % 2 unexplored  blue
                0.10 0.70 0.10;    % 3 connected   green
                1.00 0.00 0.00;    % 4 dead end    red
                1.00 0.00 1.00 ];  % 5 blocked      magenta
robotColor = [0.93 0.49 0.19];     % orange

stubLength    = 0.35;   % short stub for unknown / unconnected / unexplored (grid units)
deadEndLength = 0.50;   % dead ends are 25 cm = half a grid step

fig = figure('Name', 'Robot map', 'NumberTitle', 'off');
ax  = axes(fig, 'Position', [0.08 0.22 0.68 0.70]);

% Status line + control buttons
statusTxt = uicontrol(fig, 'Style', 'text', 'Units', 'normalized', ...
    'Position', [0.05 0.01 0.90 0.05], 'String', 'Ready.', ...
    'HorizontalAlignment', 'left', 'FontSize', 11);

onKey = @(~, e) handleKey(e, cmdBase, statusTxt);
set(fig, 'KeyPressFcn', onKey);

buttonDefs = { ...
    "Left (" + char(8592) + ")",    'l', [0.02 0.08 0.14 0.09]; ...
    "Forward (" + char(8593) + ")", 'f', [0.17 0.08 0.17 0.09]; ...
    "Right (" + char(8594) + ")",   'r', [0.35 0.08 0.14 0.09]; ...
    "AUTO-EXPLORE (a)",             'a', [0.51 0.08 0.20 0.09]; ...
    "STOP (s)",                     's', [0.72 0.08 0.13 0.09]; ...
    "Exit (e)",                     'e', [0.86 0.08 0.12 0.09] };
for k = 1:size(buttonDefs, 1)
    uicontrol(fig, 'Style', 'pushbutton', 'Units', 'normalized', ...
        'Position', buttonDefs{k, 3}, 'String', buttonDefs{k, 1}, 'FontSize', 11, ...
        'Callback', @(~, ~) sendCommand(cmdBase, buttonDefs{k, 2}, statusTxt), ...
        'KeyPressFcn', onKey);
end

while ishandle(fig)
    try
        % Download latest file
        websave("map_data.csv", url);

        % Read latest data (skip the header row)
        data = readmatrix("map_data.csv", "NumHeaderLines", 1);

        % Draw it
        drawMap(ax, data, dirX, dirY, stateColors, robotColor, stubLength, deadEndLength);
    catch err
        title(ax, "Waiting for data... " + string(err.message), 'Interpreter', 'none');
    end

    drawnow;
    pause(0.5);   % refresh twice a second
end

% ---------------------------------------------------------------------
function sendCommand(cmdBase, c, statusTxt)
    % Sends one command (f, l, r, a = auto-explore, s = stop, e = exit) to the robot.
    try
        reply = string(webread(cmdBase + c, weboptions('Timeout', 3)));
        switch reply
            case "ok"
                msg = "Sent '" + c + "'.";
            case "busy"
                msg = "Robot is still busy - wait until it stops, then try again.";
            otherwise
                msg = "Robot replied: " + reply;
        end
    catch err
        msg = "Could not reach the robot: " + string(err.message);
    end
    set(statusTxt, 'String', msg);
end

function handleKey(e, cmdBase, statusTxt)
    switch e.Key
        case 'uparrow',    sendCommand(cmdBase, 'f', statusTxt);
        case 'leftarrow',  sendCommand(cmdBase, 'l', statusTxt);
        case 'rightarrow', sendCommand(cmdBase, 'r', statusTxt);
        case 'a',          sendCommand(cmdBase, 'a', statusTxt);
        case 's',          sendCommand(cmdBase, 's', statusTxt);
        case 'e',          sendCommand(cmdBase, 'e', statusTxt);
    end
end

function drawMap(ax, data, dirX, dirY, stateColors, robotColor, stubLength, deadEndLength)
    cla(ax);
    hold(ax, 'on');
    grid(ax, 'on');

    if isempty(data)
        title(ax, "No intersections found yet");
        xlim(ax, [-2 2]); ylim(ax, [-2 2]);
        axis(ax, 'equal');
        return;
    end

    len = sqrt(dirX.^2 + dirY.^2);
    ux = dirX ./ len;           % unit vector of each direction
    uy = dirY ./ len;

    for i = 1:size(data, 1)
        isRobot = data(i, 1);
        x = data(i, 2);
        y = data(i, 3);
        states = data(i, 4:11);

        for d = 1:8
            s = states(d);
            if isnan(s), s = 0; end
            color = stateColors(s + 1, :);

            if s == 3 || s == 5   % connected / blocked: a full grid step to the neighbouring node
                dx = dirX(d);  dy = dirY(d);
            elseif s == 4    % dead end: 25 cm
                dx = ux(d) * deadEndLength;  dy = uy(d) * deadEndLength;
            else             % short stub
                dx = ux(d) * stubLength;     dy = uy(d) * stubLength;
            end

            plot(ax, [x x + dx], [y y + dy], '-', 'Color', color, 'LineWidth', 3);
        end

        plot(ax, x, y, 'o', 'MarkerSize', 7, 'MarkerFaceColor', [0.4 0.4 0.4], 'MarkerEdgeColor', 'none');

        if isRobot == 1 && size(data, 2) >= 12
            h = data(i, 12);
            hx = ux(h + 1);  hy = uy(h + 1);
            quiver(ax, x - 0.2 * hx, y - 0.2 * hy, 0.4 * hx, 0.4 * hy, 0, ...
                   'Color', robotColor, 'LineWidth', 4, 'MaxHeadSize', 2);
        end
    end

    % Legend (dummy lines, just for the key)
    keys = gobjects(7, 1);
    keys(1) = plot(ax, NaN, NaN, '-', 'Color', robotColor, 'LineWidth', 4);
    keys(2) = plot(ax, NaN, NaN, '-', 'Color', stateColors(1, :), 'LineWidth', 3);
    keys(3) = plot(ax, NaN, NaN, '-', 'Color', stateColors(2, :), 'LineWidth', 3);
    keys(4) = plot(ax, NaN, NaN, '-', 'Color', stateColors(3, :), 'LineWidth', 3);
    keys(5) = plot(ax, NaN, NaN, '-', 'Color', stateColors(4, :), 'LineWidth', 3);
    keys(6) = plot(ax, NaN, NaN, '-', 'Color', stateColors(5, :), 'LineWidth', 3);
    keys(7) = plot(ax, NaN, NaN, '-', 'Color', stateColors(6, :), 'LineWidth', 3);
    legend(ax, keys, {'Robot', 'Unknown path', 'Unconnected path', ...
                      'Unexplored path', 'Connected path', 'Dead end', 'Blocked path'}, 'Location', 'eastoutside');

    xlim(ax, [min(data(:, 2)) - 1.5, max(data(:, 2)) + 1.5]);
    ylim(ax, [min(data(:, 3)) - 1.5, max(data(:, 3)) + 1.5]);
    axis(ax, 'equal');
    % Fully explored = every heading of every node is unconnected, connected or a dead end
    allStates = data(:, 4:11);
    if all(allStates(:) == 1 | allStates(:) == 3 | allStates(:) == 4)
        note = "   FULLY EXPLORED";
    else
        note = "";
    end
    title(ax, "Robot map   (updated " + string(datetime('now', 'Format', 'HH:mm:ss')) + ")" + note);
end