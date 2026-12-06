function parts = stepReadMesh(stepFile, opts)
%STEPREADMESH  Minimal pure-MATLAB STEP (AP214/AP242) B-rep tessellator.
%
%   parts = stepReadMesh('arm6_assembly.step')
%
%   Reads every MANIFOLD_SOLID_BREP in the file and tessellates its faces.
%   Supported surfaces : PLANE, CYLINDRICAL_SURFACE
%   Supported curves   : LINE, CIRCLE, (RATIONAL) B_SPLINE_CURVE_WITH_KNOTS
%   That is everything this assembly (Open CASCADE export) uses.
%
%   Output struct array (one per solid):
%       .name      product name (e.g. 'ax3_forearm')
%       .V         Nx3 vertices  [m]   (STEP is in mm -> converted)
%       .F         Mx3 faces
%       .color     1x3 RGB from STYLED_ITEM (default grey)
%
%   Assembly placements in this file are all identity, so vertices are in
%   world coordinates of the CAD home pose.

if nargin < 2, opts = struct; end
if ~isfield(opts,'arcStepDeg'), opts.arcStepDeg = 7.5; end   % chord resolution
if ~isfield(opts,'unit'),       opts.unit = 1e-3;     end    % mm -> m

E = parseEntities(stepFile);

% ---- colours: STYLED_ITEM -> solid id
colorOf = containers.Map('KeyType','double','ValueType','any');
for id = find(strcmp(E.type,'STYLED_ITEM'))
    a = E.arg{id};
    rgb = findColour(E, a{2});
    if ~isempty(rgb), colorOf(double(a{3})) = rgb; end
end

% ---- solid -> product name via SHAPE_DEFINITION_REPRESENTATION
nameOf = containers.Map('KeyType','double','ValueType','any');
for id = find(strcmp(E.type,'SHAPE_DEFINITION_REPRESENTATION'))
    a   = E.arg{id};
    pds = E.arg{a{1}}; pd = E.arg{pds{3}}; pdf = E.arg{pd{3}}; pr = E.arg{pdf{3}};
    rep = E.arg{a{2}};
    items = rep{2};
    for k = 1:numel(items)
        if strcmp(E.type{items{k}},'MANIFOLD_SOLID_BREP')
            nameOf(double(items{k})) = pr{1};
        end
    end
end

ws = warning('off','all');  cleanup = onCleanup(@() warning(ws));
solids = find(strcmp(E.type,'MANIFOLD_SOLID_BREP'));
parts = struct('name',{},'V',{},'F',{},'color',{});
for s = solids
    shell = E.arg{E.arg{s}{2}};
    faces = shell{2};
    V = zeros(0,3); F = zeros(0,3);
    for k = 1:numel(faces)
        [v,f] = tessFace(E, faces{k}, opts);
        F = [F; f + size(V,1)]; %#ok<AGROW>
        V = [V; v];             %#ok<AGROW>
    end
    p.name  = 'solid';
    if isKey(nameOf,s), p.name = nameOf(s); end
    p.V     = V * opts.unit;
    p.F     = F;
    p.color = [0.6 0.6 0.6];
    if isKey(colorOf,s), p.color = colorOf(s); end
    parts(end+1) = p; %#ok<AGROW>
end
end

% =====================================================================
function E = parseEntities(file)
txt  = fileread(file);
i0   = strfind(txt,'DATA;');  txt = txt(i0(1)+5:end);
i1   = strfind(txt,'ENDSEC;'); txt = txt(1:i1(1)-1);
txt  = regexprep(txt,'\s+',' ');
tok  = regexp(txt,'#(\d+)\s*=\s*(.*?);(?=\s*#\d+\s*=|\s*$)','tokens');
ids  = cellfun(@(t) str2double(t{1}), tok);
n    = max(ids);
E.type = repmat({''},1,n);
E.arg  = cell(1,n);
for k = 1:numel(tok)
    body = strtrim(tok{k}{2});
    id   = ids(k);
    if body(1) == '('                       % complex entity  ( A(..) B(..) )
        E.type{id} = 'COMPLEX';
        E.arg{id}  = parseComplex(body);
    else
        p = find(body=='(',1);
        E.type{id} = strtrim(body(1:p-1));
        E.arg{id}  = parseList(body(p:end));
    end
end
end

function S = parseComplex(body)
% returns struct with a field per sub-entity name
S = struct;
inner = strtrim(body(2:end-1));
pos = 1;
while pos <= numel(inner)
    m = regexp(inner(pos:end),'^\s*([A-Z_0-9]+)\s*\(','tokens','once');
    if isempty(m), break; end
    name = m{1};
    p0 = pos + strfind(inner(pos:end),'(') - 1; p0 = p0(1);
    p1 = matchParen(inner,p0);
    S.(name) = parseList(inner(p0:p1));
    pos = p1 + 1;
end
end

function p1 = matchParen(s,p0)
d = 0; inStr = false;
for p1 = p0:numel(s)
    c = s(p1);
    if c == '''', inStr = ~inStr; end
    if inStr, continue; end
    if c == '(', d = d+1; elseif c == ')', d = d-1; if d == 0, return; end, end
end
end

function out = parseList(s)
% s = '( ... )' -> nested cell.  refs -> int64, numbers -> double,
% strings/enums -> char.
[out,~] = plist(s,1);
end

function [L,pos] = plist(s,pos)
L = {}; pos = pos+1;               % skip '('
cur = '';
while pos <= numel(s)
    c = s(pos);
    if c == ''''
        q = pos+1;
        while q <= numel(s) && ~(s(q)=='''' && (q==numel(s) || s(q+1)~='''')), q = q+1; end
        cur = s(pos:q); pos = q+1; continue
    elseif c == '('
        if ~isempty(strtrim(cur)) && ~startsWith(strtrim(cur),'''')
            % typed parameter e.g. LENGTH_MEASURE(1.E-05)
            [sub,pos] = plist(s,pos); L{end+1} = sub; cur = ''; %#ok<AGROW>
        else
            [sub,pos] = plist(s,pos); L{end+1} = sub; cur = ''; %#ok<AGROW>
        end
        % skip to separator
        while pos <= numel(s) && s(pos) == ' ', pos = pos+1; end
        if pos <= numel(s) && s(pos) == ',', pos = pos+1; end
        if pos <= numel(s) && s(pos) == ')', pos = pos+1; return; end
        continue
    elseif c == ',' || c == ')'
        t = strtrim(cur);
        if ~isempty(t), L{end+1} = convTok(t); end %#ok<AGROW>
        cur = ''; pos = pos+1;
        if c == ')', return; end
        continue
    end
    cur(end+1) = c; %#ok<AGROW>
    pos = pos+1;
end
end

function v = convTok(t)
if t(1) == '#'
    v = int64(str2double(t(2:end)));
elseif t(1) == ''''
    v = t(2:end-1);
else
    d = str2double(t);
    if isnan(d), v = t; else, v = d; end
end
end

function rgb = findColour(E, refs)
rgb = [];
stack = refs; seen = [];
while ~isempty(stack)
    r = stack{end}; stack(end) = [];
    if iscell(r), stack = [stack r]; continue; end %#ok<AGROW>
    if ~isinteger(r) || any(seen==r), continue; end
    seen(end+1) = r; %#ok<AGROW>
    if strcmp(E.type{r},'COLOUR_RGB')
        a = E.arg{r}; rgb = [a{2} a{3} a{4}]; return
    end
    a = E.arg{r};
    if iscell(a), stack = [stack a]; end %#ok<AGROW>
end
end

% =====================================================================
function P = cpoint(E,id), a = E.arg{id}; P = cell2mat(a{2}); end

function [o,z,x,y] = placement(E,id)
a = E.arg{id};
o = cpoint(E,a{2});
z = [0 0 1]; x = [1 0 0];
if numel(a) >= 3 && isinteger(a{3}), z = cpoint(E,a{3}); end
if numel(a) >= 4 && isinteger(a{4}), x = cpoint(E,a{4}); end
z = z/norm(z); x = x - dot(x,z)*z; x = x/norm(x); y = cross(z,x);
end

function [V,F] = tessFace(E, fid, opts)
a = E.arg{fid};               % ADVANCED_FACE('', (bounds), surface, sense)
bounds = a{2}; sid = a{3};
loops = cell(1,numel(bounds));
for b = 1:numel(bounds)
    fb   = E.arg{bounds{b}};  % FACE_BOUND('', loop, orient)
    lp   = loopPoints(E, fb{2}, opts);
    if strcmp(fb{3},'.F.'), lp = flipud(lp); end
    loops{b} = lp;
end
st = E.type{sid};
switch st
    case 'PLANE'
        sa = E.arg{sid}; [o,~,x,y] = placement(E,sa{2});
        U = cellfun(@(L) [(L-o)*x.' (L-o)*y.'], loops,'uni',0);
        [uv,F] = triRegion(U, []);
        V = o + uv(:,1).*x + uv(:,2).*y;
    case 'CYLINDRICAL_SURFACE'
        sa = E.arg{sid}; [o,z,x,y] = placement(E,sa{2}); R = sa{3};
        U = cell(size(loops));
        for b = 1:numel(loops)
            L  = loops{b} - o;
            th = unwrap(atan2(L*y.', L*x.'));
            U{b} = [R*th, L*z.'];
        end
        [uv,F] = triRegion(U, R*deg2rad(opts.arcStepDeg));
        th = uv(:,1)/R;
        V  = o + R*cos(th).*x + R*sin(th).*y + uv(:,2).*z;
    otherwise
        warning('stepReadMesh:surf','Unsupported surface %s skipped',st);
        V = zeros(0,3); F = zeros(0,3);
end
end

function [P,T] = triRegion(U, stripW)
% Triangulate a planar region given boundary loops (cell of Nx2).
% If stripW given, region is cut into vertical strips of that width so
% that the cylinder mapping does not create long chords.
P = zeros(0,2); T = zeros(0,3);
xs = cellfun(@(u) u(:,1), U,'uni',0); ys = cellfun(@(u) u(:,2), U,'uni',0);
ps = polyshape(xs, ys, 'Simplify', true);
if ps.NumRegions == 0, return; end
if isempty(stripW)
    pieces = {ps};
else
    [xl,yl] = boundingbox(ps);
    edges = xl(1):stripW:xl(2)+stripW;
    pieces = cell(1,numel(edges)-1);
    for k = 1:numel(edges)-1
        r = polyshape([edges(k) edges(k+1) edges(k+1) edges(k)], ...
                      [yl(1)-1 yl(1)-1 yl(2)+1 yl(2)+1]);
        pieces{k} = intersect(ps, r);
    end
end
for k = 1:numel(pieces)
    if pieces{k}.NumRegions == 0 || area(pieces{k}) < 1e-9, continue; end
    tr = triangulation(pieces{k});
    T  = [T; tr.ConnectivityList + size(P,1)]; %#ok<AGROW>
    P  = [P; tr.Points];                       %#ok<AGROW>
end
end

function L = loopPoints(E, lid, opts)
la = E.arg{lid};              % EDGE_LOOP('', (oriented edges))
oe = la{2};
L = zeros(0,3);
for k = 1:numel(oe)
    o  = E.arg{oe{k}};        % ORIENTED_EDGE('',*,*,edge,orient)
    pts = edgePoints(E, o{4}, opts);
    if strcmp(o{5},'.F.'), pts = flipud(pts); end
    if ~isempty(L) && norm(L(end,:)-pts(1,:)) < 1e-6, pts(1,:) = []; end
    L = [L; pts]; %#ok<AGROW>
end
if size(L,1) > 1 && norm(L(end,:)-L(1,:)) < 1e-6, L(end,:) = []; end
end

function pts = edgePoints(E, eid, opts)
a  = E.arg{eid};              % EDGE_CURVE('', v1, v2, geom, sameSense)
v1 = cpoint(E, E.arg{a{2}}{2});
v2 = cpoint(E, E.arg{a{3}}{2});
g  = a{4}; same = strcmp(a{5},'.T.');
if any(strcmp(E.type{g},{'SURFACE_CURVE','SEAM_CURVE'})), g = E.arg{g}{2}; end
if same, s = v1; e = v2; else, s = v2; e = v1; end
switch E.type{g}
    case 'LINE'
        pts = [s; e];
    case 'CIRCLE'
        ga = E.arg{g}; [o,~,x,y] = placement(E,ga{2}); R = ga{3};
        t1 = atan2((s-o)*y.',(s-o)*x.'); t2 = atan2((e-o)*y.',(e-o)*x.');
        if t2 <= t1 + 1e-9, t2 = t2 + 2*pi; end
        if norm(s-e) < 1e-7, t2 = t1 + 2*pi; end
        n  = max(2, ceil((t2-t1)/deg2rad(opts.arcStepDeg))+1);
        t  = linspace(t1,t2,n).';
        pts = o + R*cos(t).*x + R*sin(t).*y;
    otherwise   % B-spline (simple or complex/rational)
        pts = bsplineSample(E, g, s, e);
end
if ~same, pts = flipud(pts); end
end

function pts = bsplineSample(E, g, s, e)
if strcmp(E.type{g},'COMPLEX')
    C  = E.arg{g};
    bc = C.B_SPLINE_CURVE; kn = C.B_SPLINE_CURVE_WITH_KNOTS;
    deg = bc{1}; cp = bc{2}; mult = cell2mat(kn{1}); knots = cell2mat(kn{2});
    w = ones(1,numel(cp));
    if isfield(C,'RATIONAL_B_SPLINE_CURVE'), w = cell2mat(C.RATIONAL_B_SPLINE_CURVE{1}); end
else
    a = E.arg{g};             % ('',deg,(cps),form,closed,self,(mult),(knots),spec)
    deg = a{2}; cp = a{3}; mult = cell2mat(a{7}); knots = cell2mat(a{8});
    w = ones(1,numel(cp));
end
CP = cell2mat(cellfun(@(c) cpoint(E,c), cp(:),'uni',0));
U  = repelem(knots, mult);
n  = 120;
u  = linspace(U(deg+1), U(end-deg), n);
C  = zeros(n,3);
for i = 1:n, C(i,:) = deBoor(deg,U,CP,w(:),u(i)); end
[~,is] = min(vecnorm(C-s,2,2)); [~,ie] = min(vecnorm(C-e,2,2));
if norm(s-e) < 1e-7, pts = C;                % closed curve
elseif is <= ie,     pts = C(is:ie,:);
else,                pts = [C(is:end,:); C(1:ie,:)];
end
pts(1,:) = s; pts(end,:) = e;
end

function P = deBoor(p,U,CP,w,u)
m = numel(U); k = find(U(1:m-1) <= u & u < U(2:m), 1, 'last');
if isempty(k) || u >= U(end-p), k = find(U < U(end-p), 1, 'last'); end
idx = (k-p):k;
d = [CP(idx,:).*w(idx) w(idx)];
for r = 1:p
    for j = p:-1:r
        i = j + k - p;
        alpha = (u - U(i)) / (U(i+1+p-r) - U(i));
        d(j+1,:) = (1-alpha)*d(j,:) + alpha*d(j+1,:);
    end
end
P = d(p+1,1:3)/d(p+1,4);
end
