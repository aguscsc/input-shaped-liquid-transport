function fig = animateComparison(parts, cases, S, cfg)
%ANIMATECOMPARISON  Side-by-side 3-D animation: CAD arm + sloshing liquid.
%
%   animateComparison(parts, {C1, C2, ...}, S, cfg)   (runCase results)
%
%   Row 1-2 : full arm (STEP geometry) per variant, semi-transparent cup
%             with the liquid free surface inside (gimbal tilt visible).
%   Row 3   : close-up of each cup (cup frame).
%   Row 4   : wall-slosh history with a moving cursor.
%
%   cfg.anim.play      true  -> play in real time (x speed)
%                      false -> draw a single frame at cfg.anim.snapshotTime
%   cfg.anim.saveFile  '' | '*.gif' | '*.avi' | '*.mp4' (mp4: Win/Mac only)
%   cfg.anim.etaScale  visual exaggeration of the surface (1 = true scale)

A = cfg.anim;
nC = numel(cases);
if ~isfield(A,'snapshotTime'), A.snapshotTime = cases{1}.Tmove; end
col.ink = [82 81 78]/255;
liqCol = [0.20 0.55 0.90];

fig = figure('Name','Motion profile comparison - slosh','Color','w', ...
             'Position',[40 40 min(1900, 560*nC) 980]);
tl = tiledlayout(fig,4,nC,'TileSpacing','compact','Padding','compact');
cupId = find(strcmp({parts.name},'cup'));
H = cell(1,nC);

% common axis limits from all cup paths
allP = cell2mat(cellfun(@(c) c.p, cases(:), 'uni', 0));
lim  = [min(allP)-0.45; max(allP)+0.45];
lim(1,3) = 0; lim(2,3) = max(lim(2,3), 0.95);

for c = 1:nC
    C = cases{c};
    ax = nexttile(tl, c, [2 1]); hold(ax,'on');
    axis(ax,'equal'); axis(ax,'off');
    xlim(ax,[min(-0.25,lim(1,1)) max(1.0,lim(2,1))]); ylim(ax,[lim(1,2) lim(2,2)]); zlim(ax,[0 lim(2,3)]);
    view(ax, 30, 22); camproj(ax,'perspective'); camzoom(ax, 1.5);
    % floor
    [gx,gy] = meshgrid(linspace(-0.3,1.1,2), linspace(lim(1,2),lim(2,2),2));
    surf(ax, gx, gy, zeros(size(gx))-0.001, 'FaceColor',[0.95 0.95 0.94], 'EdgeColor','none');
    h.T = struct;
    for k = 1:numel(parts)
        g = hgtransform('Parent', ax);
        alpha = 1; if k == cupId, alpha = 0.30; end
        patch('Parent', g, 'Vertices', parts(k).V, 'Faces', parts(k).F, ...
              'FaceColor', parts(k).color, 'EdgeColor','none', 'FaceAlpha', alpha, ...
              'FaceLighting','gouraud','AmbientStrength',0.45,'BackFaceLighting','lit');
        h.T.(parts(k).name) = g;
    end
    h.liqG = hgtransform('Parent', ax);
    h.liq  = makeLiquid(h.liqG, S, cfg, liqCol);
    h.path = plot3(ax, C.p(:,1), C.p(:,2), C.p(:,3), ':', 'Color', [col.ink 0.5]);
    camlight(ax,'headlight'); light(ax,'Position',[0.5 -1 2]); lighting(ax,'gouraud');
    h.title = title(ax, sprintf('%s (%.2f s)', C.label, C.Tmove), 'FontWeight','normal', 'Color', col.ink);
    h.ax = ax;

    % close-up of the cup in its own frame
    ax2 = nexttile(tl, 2*nC + c); hold(ax2,'on'); axis(ax2,'equal'); axis(ax2,'off');
    Vc = parts(cupId).V - [0.300 0 0.650];
    patch(ax2,'Vertices',Vc,'Faces',parts(cupId).F,'FaceColor',[0.8 0.9 0.95], ...
          'EdgeColor','none','FaceAlpha',0.25);
    g2 = hgtransform('Parent', ax2);
    h.liq2 = makeLiquid(g2, S, cfg, liqCol);
    h.liq2G = g2;
    view(ax2, 20, 12); xlim(ax2,[-0.055 0.055]); ylim(ax2,[-0.055 0.055]); zlim(ax2,[-0.05 0.052]);
    camlight(ax2,'headlight'); lighting(ax2,'gouraud');
    h.t2 = title(ax2, '', 'FontWeight','normal','Color',col.ink,'FontSize',10);
    H{c} = h;
end

% slosh history with cursor
ax3 = nexttile(tl, 3*nC + 1, [1 nC]); hold(ax3,'on');
set(ax3,'Box','off','TickDir','out','XColor',col.ink,'YColor',col.ink,'GridColor',[0.85 0.85 0.83],'GridAlpha',1);
grid(ax3,'on');
for c = 1:nC
    plot(ax3, cases{c}.t, 1e3*cases{c}.etaWall, 'Color', cases{c}.color, 'LineWidth', 1.6);
end
for c = 1:nC
    xline(ax3, cases{c}.Tmove, ':', 'Color', cases{c}.color, 'HandleVisibility','off');
end
yline(ax3, 1e3*cfg.freeboard, '--', 'rim', 'Color', [0.55 0.55 0.52], 'LabelHorizontalAlignment','left','HandleVisibility','off');
legend(ax3, cellfun(@(c) c.label, cases, 'uni', 0), 'Box','off','Location','eastoutside');
ylabel(ax3,'Wall slosh [mm]'); xlabel(ax3,'Time [s]');
tStart = max(cellfun(@(c) c.t(1), cases));
tEnd   = min(cellfun(@(c) c.t(end), cases));
xlim(ax3,[tStart tEnd]);
ylim(ax3,[0 max(1e3*cfg.freeboard, 1e3*max(cellfun(@(c) c.peakEta, cases)))*1.12]);
cursor = xline(ax3, 0, '-', 'Color', col.ink, 'LineWidth', 1, 'HandleVisibility','off');
hdr = title(tl, '', 'Color', col.ink, 'FontSize', 13);
if A.etaScale ~= 1
    subtitle(tl, sprintf('liquid surface exaggerated x%g', A.etaScale), 'Color', col.ink);
end

% ---- playback ---------------------------------------------------------
writer = []; isGif = false;
if ~isempty(A.saveFile)
    [~,~,ext] = fileparts(A.saveFile);
    switch lower(ext)
        case '.gif', isGif = true; if isfile(A.saveFile), delete(A.saveFile); end
        case '.mp4', writer = VideoWriter(A.saveFile,'MPEG-4');
        otherwise,   writer = VideoWriter(A.saveFile,'Motion JPEG AVI');
    end
    if ~isempty(writer), writer.FrameRate = A.fps; open(writer); end
end

if A.play || ~isempty(A.saveFile)
    tFrames = tStart : A.speed/A.fps : tEnd;
else
    tFrames = A.snapshotTime;
end
clk = tic;
for fi = 1:numel(tFrames)
    tt = tFrames(fi);
    for c = 1:nC
        drawState(H{c}, cases{c}, tt, S, cfg, A.etaScale, parts);
    end
    cursor.Value = tt;
    hdr.String = sprintf('t = %.2f s', tt);
    if ~isempty(writer) || isGif
        drawnow;
        frm = getframe(fig);
        if isGif
            [im,map] = rgb2ind(frm.cdata, 256, 'nodither');
            if fi == 1, imwrite(im,map,A.saveFile,'gif','LoopCount',inf,'DelayTime',1/A.fps);
            else,       imwrite(im,map,A.saveFile,'gif','WriteMode','append','DelayTime',1/A.fps); end
        else
            writeVideo(writer, frm);
        end
    else
        drawnow limitrate;
        if A.play   % real-time pacing
            wait = (fi-1)/A.fps - toc(clk);
            if wait > 0, pause(wait); end
        end
    end
    if ~isvalid(fig), break; end
end
if ~isempty(writer), close(writer); end
if ~isempty(A.saveFile), fprintf('Animation saved to %s\n', A.saveFile); end
end

% =========================================================================
function L = makeLiquid(parent, S, cfg, liqCol)
nr = 14; nt = 60;
r  = linspace(0, S.R*0.995, nr).';
th = linspace(0, 2*pi, nt);
L.r = r; L.th = th;
L.X = r*cos(th); L.Y = r*sin(th);
% radial mode shapes psi_n(r) (=1 at the wall)
L.psi = zeros(nr, S.n);
for n = 1:S.n, L.psi(:,n) = besselj(1, S.xi(n)*r/S.R) / besselj(1, S.xi(n)); end
z0 = cfg.zSurface; zb = cfg.zSurface - cfg.fill;
L.z0 = z0; L.zb = zb;
L.top  = surf(L.X, L.Y, z0+0*L.X, 'Parent', parent, 'FaceColor', liqCol, 'EdgeColor','none', ...
              'FaceAlpha', 0.85, 'FaceLighting','gouraud','SpecularStrength',0.6);
L.side = surf(S.R*0.995*[1;1]*cos(th), S.R*0.995*[1;1]*sin(th), ...
              [zb*ones(1,nt); z0*ones(1,nt)], 'Parent', parent, 'FaceColor', liqCol*0.85, ...
              'EdgeColor','none','FaceAlpha',0.6);
end

function drawState(h, C, tt, S, cfg, sc, parts)
i = min(numel(C.t), max(1, round((tt - C.t(1))/cfg.dt)+1));
T = armFK(C.q(i,:));
for k = 1:numel(parts)
    h.T.(parts(k).name).Matrix = T.(parts(k).name);
end
M = eye(4); M(1:3,1:3) = C.Rm(:,:,i); M(1:3,4) = C.pO(i,:).';
h.liqG.Matrix = M;
% liquid inside the close-up also turns with the modal frame relative to cup
Rrel = C.Rc(:,:,i).' * C.Rm(:,:,i);
M2 = eye(4); M2(1:3,1:3) = Rrel; h.liq2G.Matrix = M2;
eta = surfaceEta(h.liq, C, i, sc);
for L = [h.liq h.liq2]
    L.top.ZData = L.z0 + eta;
    L.side.ZData(2,:) = L.z0 + eta(end,:);
end
phase = 'moving'; if C.t(i) > C.Tmove, phase = 'stopped'; elseif C.t(i) < 0, phase = 'at rest'; end
h.t2.String = sprintf('wall slosh %5.1f mm  (%s)', 1e3*C.etaWall(i), phase);
end

function eta = surfaceEta(L, C, i, sc)
a = C.A(i,:); b = C.B(i,:);
eta = sc * ( (L.psi*a.') * cos(L.th) + (L.psi*b.') * sin(L.th) );
end
