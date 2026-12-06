% plot_closed_loop.m -- proof that the current loop is closed.
% Plots i_ref (what the controller asks for) against i_batt (what the INA260
% measures), with rider torque and PWM duty underneath.
%
% Use: copy ride_0NN.csv off the ESP32's SD card, then run this script.
%      It asks you to pick the file. A pasted Serial Monitor log saved as
%      .csv also works (lines starting with # are skipped; no torque plot then).

[f, p] = uigetfile('*.csv', 'Pick a ride log (ride_0NN.csv)');
if isequal(f, 0), return; end
fn = fullfile(p, f);

opts = detectImportOptions(fn, 'CommentStyle', '#');
T = readtable(fn, opts);
T = T(~isnan(T.t), :);
T.t = T.t - T.t(1);                      % start at 0 s

% --- Find the part where the motor was asked to run (plus 2 s either side)
active = T.i_ref > 0.05;
if ~any(active)
    error('i_ref is never above 0.05 A in this file: the motor was not commanded. Pick a log where you pedaled.');
end
t0 = max(T.t(find(active, 1, 'first')) - 2, 0);
t1 = min(T.t(find(active, 1, 'last'))  + 2, T.t(end));
W = T(T.t >= t0 & T.t <= t1, :);
on = W.i_ref > 0.05;

% --- Numbers for the slide
err = W.i_ref(on) - W.i_batt(on);
fprintf('\nFile: %s   (window %.1f to %.1f s)\n', f, t0, t1);
fprintf('Peak battery current   : %.2f A\n', max(W.i_batt));
fprintf('Mean current while on  : %.2f A\n', mean(W.i_batt(on)));
fprintf('Mean tracking error    : %.3f A\n', mean(err));
fprintf('RMS tracking error     : %.3f A\n', sqrt(mean(err.^2)));
fprintf('Battery voltage        : %.2f V\n', median(W.v_batt));
if any(W.tripped), fprintf('WARNING: over-current trip happened in this window.\n'); end

% --- Plot
hasTorque = ismember('torque_nm', W.Properties.VariableNames);
n = 2 + hasTorque;
fig = figure('Color', 'w', 'Position', [100 100 900 250*n]);
tl = tiledlayout(n, 1, 'TileSpacing', 'compact');
title(tl, 'Closed-loop current control: measured current follows the reference', 'FontWeight', 'bold');

ax1 = nexttile;
plot(W.t, W.i_ref, 'k--', 'LineWidth', 1.8); hold on;
plot(W.t, W.i_batt, 'b-', 'LineWidth', 1.8);
ylabel('Current (A)'); grid on;
legend('i_{ref} (controller target)', 'i_{batt} (INA260 measured)', 'Location', 'best');

if hasTorque
    ax2 = nexttile;
    plot(W.t, W.torque_nm, 'Color', [0.85 0.4 0], 'LineWidth', 1.8);
    ylabel('Rider torque (N·m)'); grid on;
end

ax3 = nexttile;
plot(W.t, 100*W.throttle, 'Color', [0.1 0.6 0.2], 'LineWidth', 1.8);
ylabel('PWM duty (%)'); xlabel('Time (s)'); grid on;

linkaxes(findall(fig, 'Type', 'axes'), 'x');
xlim([t0 t1]);

[~, base] = fileparts(f);
out = fullfile(p, [base '_closed_loop.png']);
exportgraphics(fig, out, 'Resolution', 200);
fprintf('Saved plot: %s\n', out);
