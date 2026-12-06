function plotComparison(C, S, cfg)
%PLOTCOMPARISON  Static comparison figures for a cell array of runCase
%                results C (each has .label and .color).

ink = [82 81 78]/255; muted = [138 137 132]/255;
lw  = 1.6;
nC  = numel(C);
lbl = cellfun(@(c) sprintf('%s (%.2f s)', c.label, c.Tmove), C, 'uni', 0);
tMax = max(cellfun(@(c) c.Tmove, C));

%% Fig 1 - motion profile of the rail axis (all axes share the same s(t))
D6 = cfg.qB(6) - cfg.qA(6);
f1 = figure('Name','Motion profiles','Color','w','Position',[60 60 900 760]);
tl = tiledlayout(f1,4,1,'TileSpacing','compact','Padding','compact');
title(tl, sprintf('Motion profile - rail axis q6 (%.2f m stroke); all joints follow the same normalised s(t)', D6), ...
    'FontWeight','normal','Color',ink);
names = {'Position [m]','Velocity [m/s]','Acceleration [m/s^2]','Jerk [m/s^3]'};
show = find(cellfun(@(c) ~c.tilt, C));          % tilt does not change s(t)
jl = 1.25*max(cellfun(@(c) max(abs(c.s(:,4))), C(show(~strcmp(cellfun(@(c) c.profile, C(show),'uni',0),'trap')))))*abs(D6);
for k = 1:4
    ax = nexttile(tl); styleAx(ax, ink); hold(ax,'on');
    h = gobjects(0);
    for c = show
        Ck = C{c};
        if k == 4 && strcmp(Ck.profile,'trap')     % jerk = Dirac impulses
            sw = [0; cumsum(Ck.P.seg(:,1))];
            for m = 1:numel(sw)
                plot(ax, [sw(m) sw(m)], [-jl jl], '-', 'Color', [Ck.color 0.6], ...
                    'LineWidth', lw, 'HandleVisibility','off');
            end
            text(ax, 0.03, 0.85*jl, 'trapezoid: infinite jerk (impulses)', 'Color', ink, 'FontSize', 9);
            continue
        end
        h(end+1) = plot(ax, Ck.t, Ck.s(:,k)*D6, 'Color', Ck.color, 'LineWidth', lw); %#ok<AGROW>
    end
    if k == 4, ylim(ax, [-jl jl]*1.1); end
    ylabel(ax, names{k}); xlim(ax, [-0.05 tMax*1.06]);
    if k == 1, legend(ax, h, lbl(show), 'Location','southeast','Box','off'); end
end
xlabel(ax,'Time [s]');

%% Fig 2 - side force felt by the liquid (cup frame, mode-1 point)
f2 = figure('Name','Liquid side force','Color','w','Position',[90 90 900 560]);
tl = tiledlayout(f2,2,1,'TileSpacing','compact','Padding','compact');
title(tl,'Specific force felt by the liquid (cup frame, at the mode-1 slosh point)', ...
    'FontWeight','normal','Color',ink);
ax = nexttile(tl); styleAx(ax,ink); hold(ax,'on');
for c = 1:nC, plot(ax, C{c}.t, hypot(C{c}.f(:,1),C{c}.f(:,2)), 'Color', C{c}.color, 'LineWidth', lw); end
ylabel(ax,'Side force |f_{xy}| [m/s^2]'); legend(ax, lbl, 'Box','off');
moveLines(ax, C);
ax = nexttile(tl); styleAx(ax,ink); hold(ax,'on');
for c = 1:nC, plot(ax, C{c}.t, C{c}.f(:,3)-S.g, 'Color', C{c}.color, 'LineWidth', lw); end
ylabel(ax,'Axial f_z - g [m/s^2]'); xlabel(ax,'Time [s]');
moveLines(ax, C);

%% Fig 3 - slosh height and excitation spectrum
f3 = figure('Name','Slosh','Color','w','Position',[120 120 900 720]);
tl = tiledlayout(f3,2,1,'TileSpacing','compact','Padding','compact');
title(tl, sprintf('Liquid slosh - water, R = %.0f mm, fill %.0f mm, f_1 = %.2f Hz', ...
    1e3*S.R, 1e3*S.h, S.f(1)), 'FontWeight','normal','Color',ink);
ax = nexttile(tl); styleAx(ax,ink); hold(ax,'on');
lg = cell(1,nC);
for c = 1:nC
    plot(ax, C{c}.t, 1e3*C{c}.etaWall, 'Color', C{c}.color, 'LineWidth', lw);
    lg{c} = sprintf('%s: peak %.1f / residual %.1f mm', C{c}.label, 1e3*C{c}.peakEta, 1e3*C{c}.residual);
end
yline(ax, 1e3*cfg.freeboard, '--', sprintf('rim (freeboard %.0f mm)',1e3*cfg.freeboard), ...
    'Color', muted, 'LabelHorizontalAlignment','left', 'FontSize',9, 'HandleVisibility','off');
moveLines(ax, C);
ylabel(ax,'Max wall rise \eta_{wall} [mm]'); xlabel(ax,'Time [s]');
ylim(ax,[0 max(1e3*cfg.freeboard, 1e3*max(cellfun(@(c) c.peakEta, C)))*1.15]);
legend(ax, lg, 'Box','off','Location','northeast');

ax = nexttile(tl); styleAx(ax,ink); hold(ax,'on');
Amax = 0;
for c = 1:nC
    [fq,Am] = lateralSpectrum(C{c}, cfg.dt);
    plot(ax, fq, Am, 'Color', C{c}.color, 'LineWidth', lw); Amax = max(Amax, max(Am));
end
set(ax,'YScale','log');
for n = 1:S.n
    xline(ax, S.f(n), ':', sprintf('mode %d',n), 'Color', muted, 'FontSize', 9, ...
        'LabelVerticalAlignment','bottom', 'HandleVisibility','off');
end
xlim(ax,[0 12]); ylim(ax, [Amax*1e-5 Amax*2]);
xlabel(ax,'Frequency [Hz]'); ylabel(ax,'|F_{side}(f)| [m/s]');
legend(ax, cellfun(@(c) c.label, C,'uni',0), 'Box','off');
title(ax,'Spectrum of the side force - energy at the slosh frequency is what is left sloshing', ...
    'FontWeight','normal','Color',ink,'FontSize',10);

if isfield(cfg,'sweep') && ~cfg.sweep, return; end
iS = find(cellfun(@(c) strcmp(c.profile,'scurve') && strcmp(c.shaper,'none') && ~c.tilt, C), 1);
iO = nC;                                         % last = optimised
iT = find(cellfun(@(c) strcmp(c.profile,'trap'), C), 1);

%% Fig 4 - jerk-time sweep (plain S-curve tuning)
Tj = linspace(0.02, 0.65, 40);
res = zeros(size(Tj)); pk = res; Tm = res;
c2 = cfg; c2.tSettle = 2.0;
for k = 1:numel(Tj)
    R = runCase(struct('profile','scurve','jerkTime',Tj(k)), c2, S);
    res(k) = R.residual; pk(k) = R.peakEta; Tm(k) = R.Tmove;
end
cS = C{iS}.color; cT = C{iT}.color;
f4 = figure('Name','Jerk sweep','Color','w','Position',[150 150 900 560]);
tl = tiledlayout(f4,2,1,'TileSpacing','compact','Padding','compact');
title(tl,'Plain S-curve tuning: jerk (ramp) time T_j vs slosh period T_1', ...
    'FontWeight','normal','Color',ink);
ax = nexttile(tl); styleAx(ax,ink); hold(ax,'on');
plot(ax, Tj*S.f(1), 1e3*res, 'Color', cS, 'LineWidth', lw);
plot(ax, Tj*S.f(1), 1e3*pk,  'Color', cS, 'LineWidth', 1, 'LineStyle','--');
yline(ax, 1e3*C{iT}.residual, '-', 'trapezoid residual', 'Color', cT, 'LineWidth', lw, ...
    'FontSize', 9, 'LabelHorizontalAlignment','right', 'HandleVisibility','off');
yline(ax, 1e3*C{iT}.peakEta, '--', 'trapezoid peak', 'Color', cT, ...
    'FontSize', 9, 'LabelHorizontalAlignment','right', 'HandleVisibility','off');
xline(ax, C{iS}.P.seg(1,1)*S.f(1), ':', 'default jmax', 'Color', muted, 'FontSize', 9, 'HandleVisibility','off');
for m = 1:2, xline(ax, m, ':', sprintf('T_j = %dT_1',m), 'Color', muted, 'FontSize', 9, 'HandleVisibility','off'); end
ylabel(ax,'Slosh [mm]');
legend(ax,{'S-curve residual','S-curve peak'},'Box','off','Location','northwest');
ax = nexttile(tl); styleAx(ax,ink); hold(ax,'on');
plot(ax, Tj*S.f(1), Tm, 'Color', cS, 'LineWidth', lw);
yline(ax, C{iT}.Tmove, '-', 'trapezoid', 'Color', cT, 'LineWidth', lw, 'FontSize', 9);
xlabel(ax,'T_j / T_1  (jerk time over first slosh period)'); ylabel(ax,'Move time [s]');

%% Fig 5 - gimbal tilt of the optimised move + robustness to fill level
Co = C{iO};
f5 = figure('Name','Gimbal tilt and robustness','Color','w','Position',[180 180 900 700]);
tl = tiledlayout(f5,3,1,'TileSpacing','compact','Padding','compact');
title(tl, sprintf('%s: gimbal command and robustness', Co.label), 'FontWeight','normal','Color',ink);
ax = nexttile(tl); styleAx(ax,ink); hold(ax,'on');
pitch = rad2deg(Co.q(:,4) + Co.q(:,2) + Co.q(:,3)); roll = rad2deg(Co.q(:,5));
plot(ax, Co.t, pitch, 'Color', [42 120 214]/255, 'LineWidth', lw);
plot(ax, Co.t, roll,  'Color', [235 104 52]/255, 'LineWidth', lw);
ylabel(ax,'Cup tilt [deg]'); legend(ax,{'pitch (q4 rel. level)','roll (q5)'},'Box','off');
moveLines(ax, {Co});
ax = nexttile(tl); styleAx(ax,ink); hold(ax,'on');
plot(ax, Co.t, gradient(pitch, cfg.dt), 'Color', [42 120 214]/255, 'LineWidth', lw);
plot(ax, Co.t, gradient(roll,  cfg.dt), 'Color', [235 104 52]/255, 'LineWidth', lw);
ylabel(ax,'Tilt rate [deg/s]'); xlabel(ax,'Time [s]');
moveLines(ax, {Co});

% fill-level robustness: shaper/tilt designed for the nominal fill
fills = linspace(0.035, 0.090, 12);
rS = zeros(size(fills)); rO = rS; pS = rS; pO = rS;
for k = 1:numel(fills)
    S2 = sloshParams(cfg.cupR, fills(k), cfg.liquid, S.n);
    c2 = cfg; c2.fill = fills(k); c2.zSurface = cfg.cupBottom + fills(k);
    c2.freeboard = cfg.cupRim - c2.zSurface; c2.tSettle = 2.0;
    v = rmfield(C{iS}, setdiff(fieldnames(C{iS}), {'label','profile','jerkTime','tilt','tiltGain','shaper','color'}));
    R = runCase(v, c2, S2); rS(k) = R.residual; pS(k) = R.peakEta;
    v = rmfield(Co, setdiff(fieldnames(Co), {'label','profile','jerkTime','tilt','tiltGain','shaper','color'}));
    v.designModel = S;                       % tuned for the nominal fill
    R = runCase(v, c2, S2); rO(k) = R.residual; pO(k) = R.peakEta;
end
ax = nexttile(tl); styleAx(ax,ink); hold(ax,'on');
plot(ax, 1e3*fills, 1e3*pS, '--', 'Color', C{iS}.color, 'LineWidth', 1);
plot(ax, 1e3*fills, 1e3*rS, '-',  'Color', C{iS}.color, 'LineWidth', lw);
plot(ax, 1e3*fills, 1e3*pO, '--', 'Color', Co.color, 'LineWidth', 1);
plot(ax, 1e3*fills, 1e3*rO, '-',  'Color', Co.color, 'LineWidth', lw);
xline(ax, 1e3*cfg.fill, ':', 'design fill', 'Color', muted, 'FontSize', 9, 'HandleVisibility','off');
set(ax,'YScale','log');
xlabel(ax,'Actual fill depth [mm]  (optimised move tuned for the design fill)');
ylabel(ax,'Slosh [mm]');
legend(ax,{[C{iS}.label ' peak'], [C{iS}.label ' residual'], 'optimised peak', 'optimised residual'}, ...
    'Box','off','Location','eastoutside');
end

% -------------------------------------------------------------------------
function [fq, Amp] = lateralSpectrum(C, dt)
in = C.t <= C.Tmove + 0.05;
x = C.f(in,1:2);  N = 2^nextpow2(8*size(x,1));
X = fft(x, N)*dt;
fq = (0:N/2-1).'/(N*dt);
Amp = vecnorm(X(1:N/2,:),2,2);
end

function moveLines(ax, C)
for c = 1:numel(C)
    xline(ax, C{c}.Tmove, ':', 'Color', C{c}.color, 'LineWidth', 1, 'HandleVisibility','off');
end
end

function styleAx(ax, ink)
set(ax,'Box','off','TickDir','out','XColor',ink,'YColor',ink, ...
    'GridColor',[0.85 0.85 0.83],'GridAlpha',1,'FontSize',10);
grid(ax,'on');
end
