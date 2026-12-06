classdef arm_gui < handle
%ARM_GUI  Control panel + live 3D view for the anti-slosh arm (model arm.slx).
%
%   app = arm_gui;      opens the window (and loads arm.slx if needed)
%
%   Two input modes (switch at the top):
%     Joints     - Base / Shoulder / Elbow sliders and fields (direct problem).
%                  X/Y/Z show where the cup will be (forward kinematics).
%     Cartesian  - X / Y / Z of the cup [mm] (inverse problem, arm_ik.m).
%                  The joint rows show the angles the IK finds; Go refuses
%                  points out of reach or outside the joint limits.
%   Either way, sliders / fields only change the PENDING target. Nothing
%   reaches the model until Go: Go writes the joint angles into the
%   Setpoints Constants with set_param. Home sets everything to 0 and sends
%   it. Start/Stop run the model (paced, real time); while it runs a timer
%   reads the servo angles and the slosh back and redraws the arm, the
%   liquid surface, the gauge and the spill lamp.
%
%   Lock cup on: the cup is kept level (q4 = -(q2+q3)). Off: the Pour angle
%   is used for q4. Sent on Go to Setpoints/Lock pour: 0 = locked, 1 = unlocked.
%
%   Routines (arm_trajectories.m): pick one and press Run. The GUI sends the
%   waypoints one by one: send, wait until the servo model has arrived and
%   stopped, wait the dwell time, send the next. Abort, Go or Home stop it.
%   Run starts the simulation if it is not running.

    properties (Constant)
        mdl    = 'arm'
        period = 0.05          % redraw period [s] (20 Hz)
        arriveTol   = 0.3      % waypoint reached: every joint within this [deg] ...
        arriveSpeed = 0.5      % ... and slower than this [deg/s] ...
        arriveTicks = 3        % ... for this many timer ticks in a row
        moveTimeout = 20       % give up waiting for a waypoint after this [s]
        pourSign    = 1       % model Setpoints: unlocked q4 = level + pourSign*pour
    end

    properties
        UIFigure
        ModeSwitch             % 'Joints' / 'Cartesian'
        Sliders                % [Base Shoulder Elbow Pour]
        Fields
        XYZSliders             % [X Y Z]
        XYZFields
        IKok = true            % last IK preview reachable and within limits
        RoutineDrop            % routine selector
        RunButton
        AbortButton
        RunLabel
        Routines               % struct array from arm_trajectories
        Run = struct('k', 0, 'wp', 0, 'state', 'idle', 't0', 0, 'settled', 0)  % runner state
        StartButton
        StopButton
        GoButton
        HomeButton
        ZVDSwitch
        TiltSwitch
        LockSwitch
        AngleLabel
        Gauge
        Lamp
        StatusLabel
        Ax
        Patches
        Surf
        Parts
        T0home
        p
        m
        Rr
        Th
        Shape
        Tmr
    end

    properties (Constant, Access = private)
        % joint name, Setpoints Constant, slider limits [deg], grid row
        Joints = {'Base',     'q1_base',     [-180 180], 3
                  'Shoulder', 'q2_shoulder', [ -90  90], 4
                  'Elbow',    'q3_elbow',    [ -45  45], 5
                  'Pour',     'q4_pour',     [   0  45], 9}
        % cup position name, limits [mm], grid row
        Cart   = {'X [mm]', [-700  700], 6
                  'Y [mm]', [-700  700], 7
                  'Z [mm]', [   0 1000], 8}
    end

    methods
        function app = arm_gui
            here = fileparts(mfilename('fullpath'));
            addpath(here, fullfile(here, 'meshes'), fullfile(here, '..', 'simulation_1st'));
            app.p = params();  app.m = slosh_model(app.p);
            assignin('base', 'p', app.p);  assignin('base', 'm', app.m);
            load_system(fullfile(here, [app.mdl '.slx']));
            app.buildUI();
            app.buildScene(here);
            app.readModel();
            app.onMode();
            app.Routines = arm_trajectories(cell2mat(app.Joints(1:3,3)));   % checked against the slider limits
            app.RoutineDrop.Items = {app.Routines.name};
            app.Tmr = timer('ExecutionMode', 'fixedRate', 'Period', app.period, ...
                            'BusyMode', 'drop', 'TimerFcn', @(~,~) app.refresh());
            start(app.Tmr);
        end

        function delete(app)
            if ~isempty(app.Tmr) && isvalid(app.Tmr), stop(app.Tmr); delete(app.Tmr); end
            if bdIsLoaded(app.mdl) && ~strcmp(get_param(app.mdl, 'SimulationStatus'), 'stopped')
                set_param(app.mdl, 'SimulationCommand', 'stop');
            end
            if ~isempty(app.UIFigure) && isvalid(app.UIFigure), delete(app.UIFigure); end
        end
    end

    %% ------------------------------------------------------------ callbacks
    methods (Access = private)
        function onSlider(app, k)              % joint slider moved -> field follows
            app.Fields(k).Value = round(app.Sliders(k).Value, 1);
            app.syncXYZ();
        end

        function onField(app, k)               % joint angle typed -> slider follows
            app.Sliders(k).Value = app.Fields(k).Value;
            app.syncXYZ();
        end

        function onXYZSlider(app, k)           % cup position slider -> field, IK preview
            app.XYZFields(k).Value = round(app.XYZSliders(k).Value);
            app.previewIK();
        end

        function onXYZField(app, k)            % cup position typed -> slider, IK preview
            app.XYZSliders(k).Value = app.XYZFields(k).Value;
            app.previewIK();
        end

        function onMode(app)
            cart = app.isCartesian();
            set([app.Sliders(1:3) app.Fields(1:3)], 'Enable', app.onOff(~cart));
            set([app.XYZSliders app.XYZFields],     'Enable', app.onOff(cart));
            if cart
                app.previewIK();                % joint rows now show the IK answer
            else
                app.IKok = true;
                app.syncXYZ();                  % X/Y/Z now show the forward kinematics
                app.StatusLabel.Text = 'Joint mode';
            end
        end

        function onGo(app)                     % Go button: manual target
            app.stopRoutine('stopped by Go');
            if app.isCartesian()
                app.previewIK();
                if ~app.IKok, return, end       % status already says why
            end
            app.send();
        end

        function send(app)                     % the only place targets reach the model
            for k = 1:4
                set_param([app.mdl '/Setpoints/' app.Joints{k,2}], 'Value', ...
                          num2str(app.Fields(k).Value));
            end
            locked = strcmp(app.LockSwitch.Value, 'On');
            set_param([app.mdl '/Setpoints/Lock pour'], 'Value', num2str(~locked));   % 0 = locked, 1 = unlocked
            if locked, mode = 'cup locked'; else, mode = 'cup unlocked'; end
            app.StatusLabel.Text = sprintf('Sent: base %.1f, shoulder %.1f, elbow %.1f, pour %.1f deg (%s)', ...
                app.Fields(1).Value, app.Fields(2).Value, app.Fields(3).Value, app.Fields(4).Value, mode);
        end

        function onHome(app)
            app.stopRoutine('stopped by Home');
            for k = 1:4
                app.Sliders(k).Value = 0;  app.Fields(k).Value = 0;
            end
            app.syncXYZ();                     % X/Y/Z of the home pose (so IK gives 0 too)
            app.send();
        end

        function onRun(app)
            k = find(strcmp({app.Routines.name}, app.RoutineDrop.Value), 1);
            if isempty(k), return, end
            if strcmp(get_param(app.mdl, 'SimulationStatus'), 'stopped')
                app.onStart();                  % run needs the simulation going
            end
            app.Run = struct('k', k, 'wp', 0, 'state', 'next', 't0', 0, 'settled', 0);
            app.RunButton.Enable = 'off';  app.AbortButton.Enable = 'on';
            app.RunLabel.Text = ['Starting: ' app.Routines(k).name];
        end

        function onAbort(app)
            app.stopRoutine('aborted');
        end

        function onStart(app)
            if ~strcmp(get_param(app.mdl, 'SimulationStatus'), 'stopped'), return, end
            try, set_param(app.mdl, 'SimMechanicsOpenEditorOnUpdate', 'off'); catch, end  % our view only
            set_param(app.mdl, 'BufferReuse', 'off');   % keep block outputs readable while running
            set_param(app.mdl, 'SimulationCommand', 'start');
            app.StatusLabel.Text = 'Running';
        end

        function onStop(app)
            app.stopRoutine('stopped by Stop');
            if ~strcmp(get_param(app.mdl, 'SimulationStatus'), 'stopped')
                set_param(app.mdl, 'SimulationCommand', 'stop');
            end
            app.StatusLabel.Text = 'Stopped';
        end

        function onZVD(app)                    % model Switch passes ZVD when Constant > 0
            set_param([app.mdl '/Constant'], 'Value', num2str(strcmp(app.ZVDSwitch.Value, 'On')));
        end

        function onTilt(app)
            set_param([app.mdl '/Tilt/kTilt (1 on, 0 off)'], 'Gain', ...
                      num2str(strcmp(app.TiltSwitch.Value, 'On')));
        end

        function onLock(app)
            locked = strcmp(app.LockSwitch.Value, 'On');
            set([app.Sliders(4) app.Fields(4)], 'Enable', app.onOff(~locked));
        end
    end

    %% ---------------------------------------------- direct / inverse problem
    methods (Access = private)
        function tf = isCartesian(app)
            tf = strcmp(app.ModeSwitch.Value, 'Cartesian');
        end

        function syncXYZ(app)
            % direct problem: pending joint angles -> cup position in the X/Y/Z rows
            q = [app.Fields(1:3).Value] * pi/180;
            q = [q, -(q(2)+q(3)), 0];                       % cup level (position does not depend on it)
            T = arm_fk(q, app.p.arm);
            xyz = 1e3 * T{6}(1:3,4).';
            for k = 1:3
                v = min(max(xyz(k), app.Cart{k,2}(1)), app.Cart{k,2}(2));
                app.XYZFields(k).Value = round(v);  app.XYZSliders(k).Value = v;
            end
        end

        function previewIK(app)
            % inverse problem: X/Y/Z rows -> joint angles shown in the joint rows
            xyz = [app.XYZFields.Value] / 1e3;
            [q, ok, msg] = arm_ik(xyz, 0, app.p.arm);
            qd  = q(1:3).' * 180/pi;
            % joint limits of the sliders
            bad = {};
            for k = 1:3
                lim = app.Joints{k,3};
                if qd(k) < lim(1) - 1e-6 || qd(k) > lim(2) + 1e-6
                    bad{end+1} = sprintf('%s %.1f deg (limit %g to %g)', app.Joints{k,1}, qd(k), lim(1), lim(2)); %#ok<AGROW>
                end
            end
            app.IKok = ok && isempty(bad);
            % show the answer in the joint rows (clamped so the sliders accept it)
            for k = 1:3
                lim = app.Joints{k,3};
                v = min(max(qd(k), lim(1)), lim(2));
                app.Fields(k).Value = round(v, 1);  app.Sliders(k).Value = v;
            end
            if ~ok
                app.StatusLabel.Text = ['IK: ' msg];
            elseif ~isempty(bad)
                app.StatusLabel.Text = ['IK: outside joint limits -> ' strjoin(bad, ', ')];
            else
                app.StatusLabel.Text = sprintf('IK ok: base %.1f, shoulder %.1f, elbow %.1f deg', qd);
            end
        end
    end

    %% ------------------------------------------------- routines (waypoint runner)
    methods (Access = private)
        function stopRoutine(app, why)
            if app.Run.k == 0, return, end
            app.RunLabel.Text = sprintf('%s: %s at waypoint %d', app.Routines(app.Run.k).name, why, app.Run.wp);
            app.Run = struct('k', 0, 'wp', 0, 'state', 'idle', 't0', 0, 'settled', 0);
            app.RunButton.Enable = 'on';  app.AbortButton.Enable = 'off';
        end

        function stepRoutine(app, q, qd)
            % called every timer tick with the servo model's q [rad] and qd [rad/s]
            if app.Run.k == 0, return, end
            R = app.Routines(app.Run.k);
            switch app.Run.state
                case 'next'                                    % send the next waypoint
                    app.Run.wp = app.Run.wp + 1;
                    if app.Run.wp > size(R.q, 1)
                        app.stopRoutine('finished');
                        return
                    end
                    i = app.Run.wp;
                    for j = 1:3
                        app.Fields(j).Value = R.q(i,j);  app.Sliders(j).Value = R.q(i,j);
                    end
                    lim = app.Joints{4,3};
                    v = min(max(R.pour(i), lim(1)), lim(2));
                    app.Fields(4).Value = v;  app.Sliders(4).Value = v;
                    app.LockSwitch.Value = app.onOff(R.locked(i));  app.onLock();
                    app.syncXYZ();
                    app.send();
                    app.Run.state = 'moving';  app.Run.t0 = tic;  app.Run.settled = 0;
                    app.RunLabel.Text = sprintf('%s: waypoint %d/%d, moving', R.name, i, size(R.q,1));

                case 'moving'                                  % wait until arrived and stopped
                    i = app.Run.wp;
                    tgt = [R.q(i,:), -(R.q(i,2)+R.q(i,3)) + ~R.locked(i)*app.pourSign*R.pour(i)];   % q1..q4 [deg]
                    err = abs(q(1:4).'*180/pi - tgt);
                    spd = abs(qd(1:4).'*180/pi);
                    if all(err < app.arriveTol) && all(spd < app.arriveSpeed)
                        app.Run.settled = app.Run.settled + 1;
                    else
                        app.Run.settled = 0;
                    end
                    if app.Run.settled >= app.arriveTicks
                        app.Run.state = 'dwell';  app.Run.t0 = tic;
                        app.RunLabel.Text = sprintf('%s: waypoint %d/%d, arrived, waiting %.1f s', ...
                                                    R.name, i, size(R.q,1), R.dwell(i));
                    elseif toc(app.Run.t0) > app.moveTimeout
                        app.stopRoutine(sprintf('waypoint not reached in %g s (max error %.1f deg)', ...
                                                app.moveTimeout, max(err)));
                    end

                case 'dwell'                                   % wait, then next waypoint
                    if toc(app.Run.t0) >= R.dwell(app.Run.wp)
                        app.Run.state = 'next';
                    end
            end
        end
    end

    %% ------------------------------------------------- live view (timer)
    methods (Access = private)
        function refresh(app)
            if ~isvalid(app.UIFigure), return, end
            if ~strcmp(get_param(app.mdl, 'SimulationStatus'), 'running'), return, end
            try
                rto = get_param([app.mdl '/servos/trapezoid planner'], 'RuntimeObject');
                q  = rto.OutputPort(1).Data;                               % 5x1 rad
                qd = rto.OutputPort(2).Data;                               % 5x1 rad/s
                H = app.rtOut([app.mdl '/Gain']);                          % mm
                A = app.rtOut([app.mdl '/Subsystem/Integrator1']);         % [Ax;Ay] m
            catch
                return                                                     % not ready yet
            end
            if numel(q) < 5, return, end
            app.stepRoutine(q, qd);
            app.drawArm(q(:).', A);
            app.AngleLabel.Text = sprintf('Actual: base %6.1f   shoulder %6.1f   elbow %6.1f   pitch %6.1f   roll %6.1f deg', q*180/pi);
            app.Gauge.Value = min(max(H(1), app.Gauge.Limits(1)), app.Gauge.Limits(2));
            if H(1) > 1e3*app.p.freeboard
                app.Lamp.Color = [0.85 0.1 0.1];
            else
                app.Lamp.Color = [0.1 0.7 0.2];
            end
            drawnow limitrate
        end

        function y = rtOut(~, blk)
            rto = get_param(blk, 'RuntimeObject');
            y = rto.OutputPort(1).Data;
        end

        function drawArm(app, q, A)
            T0 = arm_fk(q, app.p.arm);
            for b = 1:numel(app.Parts)                 % same as robot_compare.m
                i = app.Parts(b).frame;
                M = T0{i+1} / app.T0home{i+1};
                V = (M * [app.Parts(b).V, ones(size(app.Parts(b).V,1),1)].').';
                set(app.Patches(b), 'Vertices', V(:,1:3));
            end
            % liquid surface in the cup frame, mode 1 shape, tilted by the slosh
            Tc  = T0{6};
            eta = (A(1)*cos(app.Th) + A(2)*sin(app.Th)) .* app.Shape;
            P   = [app.Rr(:).*cos(app.Th(:)), app.Rr(:).*sin(app.Th(:)), app.p.surfOffset + eta(:)];
            W   = Tc(1:3,4).' + P * Tc(1:3,1:3).';
            set(app.Surf, 'XData', reshape(W(:,1), size(app.Rr)), ...
                          'YData', reshape(W(:,2), size(app.Rr)), ...
                          'ZData', reshape(W(:,3), size(app.Rr)));
        end
    end

    %% ------------------------------------------------------------ building
    methods (Access = private)
        function buildUI(app)
            app.UIFigure = uifigure('Name', 'Anti-slosh arm', 'Position', [80 40 1250 870], ...
                                    'CloseRequestFcn', @(~,~) delete(app));
            g = uigridlayout(app.UIFigure, [1 2], 'ColumnWidth', {430, '1x'});

            left = uigridlayout(g, [16 3], 'ColumnWidth', {70, '1x', 70}, ...
                'RowHeight', {30, 25, 42, 42, 42, 42, 42, 42, 42, 35, 35, 32, 28, 70, 110, '1x'});

            % row 1: input mode
            t = uilabel(left, 'Text', 'Input', 'FontWeight', 'bold');
            t.Layout.Row = 1;  t.Layout.Column = 1;
            app.ModeSwitch = uiswitch(left, 'slider', 'Items', {'Joints', 'Cartesian'}, ...
                                      'ValueChangedFcn', @(~,~) app.onMode());
            app.ModeSwitch.Layout.Row = 1;  app.ModeSwitch.Layout.Column = 2;
            t = uilabel(left, 'Text', 'Joint angles (deg) / cup position (mm)', 'FontAngle', 'italic', 'FontSize', 11);
            t.Layout.Row = 2;  t.Layout.Column = [1 3];

            % joint rows
            for k = 1:4
                row = app.Joints{k,4};
                lb = uilabel(left, 'Text', app.Joints{k,1});
                lb.Layout.Row = row;  lb.Layout.Column = 1;
                lim = app.Joints{k,3};
                s = uislider(left, 'Limits', lim, 'MajorTicks', linspace(lim(1), lim(2), 7), ...
                             'ValueChangingFcn', @(~,e) set(app.Fields(k), 'Value', round(e.Value,1)), ...
                             'ValueChangedFcn', @(~,~) app.onSlider(k));
                s.Layout.Row = row;  s.Layout.Column = 2;
                f = uieditfield(left, 'numeric', 'Limits', lim, 'ValueDisplayFormat', '%.1f', ...
                                'ValueChangedFcn', @(~,~) app.onField(k));
                f.Layout.Row = row;  f.Layout.Column = 3;
                if k == 1, app.Sliders = s; app.Fields = f;
                else,      app.Sliders(k) = s; app.Fields(k) = f; end
            end

            % cup position rows
            for k = 1:3
                row = app.Cart{k,3};  lim = app.Cart{k,2};
                lb = uilabel(left, 'Text', app.Cart{k,1});
                lb.Layout.Row = row;  lb.Layout.Column = 1;
                s = uislider(left, 'Limits', lim, 'MajorTicks', linspace(lim(1), lim(2), 6), ...
                             'ValueChangingFcn', @(~,e) set(app.XYZFields(k), 'Value', round(e.Value)), ...
                             'ValueChangedFcn', @(~,~) app.onXYZSlider(k));
                s.Layout.Row = row;  s.Layout.Column = 2;
                f = uieditfield(left, 'numeric', 'Limits', lim, 'ValueDisplayFormat', '%.0f', ...
                                'ValueChangedFcn', @(~,~) app.onXYZField(k));
                f.Layout.Row = row;  f.Layout.Column = 3;
                if k == 1, app.XYZSliders = s; app.XYZFields = f;
                else,      app.XYZSliders(k) = s; app.XYZFields(k) = f; end
            end

            app.StartButton = app.button(left, 'Start', 10, 1, @(~,~) app.onStart());
            app.StopButton  = app.button(left, 'Stop',  10, 3, @(~,~) app.onStop());
            app.GoButton    = app.button(left, 'Go',    11, [1 2], @(~,~) app.onGo());
            app.HomeButton  = app.button(left, 'Home',  11, 3, @(~,~) app.onHome());
            app.GoButton.FontWeight = 'bold';

            % routines: selector + Run, progress + Abort
            app.RoutineDrop = uidropdown(left, 'Items', {'(none)'});
            app.RoutineDrop.Layout.Row = 12;  app.RoutineDrop.Layout.Column = [1 2];
            app.RunButton   = app.button(left, 'Run', 12, 3, @(~,~) app.onRun());
            app.RunLabel    = uilabel(left, 'Text', 'Routine: idle', 'FontSize', 11, 'WordWrap', 'on');
            app.RunLabel.Layout.Row = 13;  app.RunLabel.Layout.Column = [1 2];
            app.AbortButton = app.button(left, 'Abort', 13, 3, @(~,~) app.onAbort());
            app.AbortButton.Enable = 'off';

            sw = uigridlayout(left, [2 3], 'RowHeight', {22, 25}, 'Padding', 0);
            sw.Layout.Row = 14;  sw.Layout.Column = [1 3];
            names = {'ZVD', 'Tilt comp', 'Lock cup'};
            for k = 1:3
                l = uilabel(sw, 'Text', names{k}, 'HorizontalAlignment', 'center');
                l.Layout.Row = 1;  l.Layout.Column = k;
                s = uiswitch(sw, 'slider');
                s.Layout.Row = 2;  s.Layout.Column = k;
                switch k
                    case 1, app.ZVDSwitch = s;  s.ValueChangedFcn = @(~,~) app.onZVD();
                    case 2, app.TiltSwitch = s; s.ValueChangedFcn = @(~,~) app.onTilt();
                    case 3, app.LockSwitch = s; s.ValueChangedFcn = @(~,~) app.onLock();
                end
            end

            st = uigridlayout(left, [2 2], 'ColumnWidth', {'1x', 60}, 'RowHeight', {'1x', 20}, 'Padding', 0);
            st.Layout.Row = 15;  st.Layout.Column = [1 3];
            app.Gauge = uigauge(st, 'semicircular', 'Limits', [0 15], ...
                'ScaleColors', {[0.2 0.7 0.3], [0.9 0.2 0.2]}, ...
                'ScaleColorLimits', [0 1e3*app.p.freeboard; 1e3*app.p.freeboard 15]);
            app.Gauge.Layout.Row = 1;  app.Gauge.Layout.Column = 1;
            app.Lamp = uilamp(st, 'Color', [0.6 0.6 0.6]);
            app.Lamp.Layout.Row = 1;  app.Lamp.Layout.Column = 2;
            l = uilabel(st, 'Text', 'Slosh height at the wall [mm] (red = over the rim)', 'FontSize', 11);
            l.Layout.Row = 2;  l.Layout.Column = [1 2];

            info = uigridlayout(left, [2 1], 'RowHeight', {40, '1x'}, 'Padding', 0);
            info.Layout.Row = 16;  info.Layout.Column = [1 3];
            app.AngleLabel = uilabel(info, 'Text', 'Actual: -', 'WordWrap', 'on', 'FontName', 'monospaced');
            app.StatusLabel = uilabel(info, 'Text', 'Stopped', 'WordWrap', 'on', 'VerticalAlignment', 'top');

            app.Ax = uiaxes(g);
            app.Ax.Layout.Row = 1;  app.Ax.Layout.Column = 2;
        end

        function b = button(~, parent, txt, row, col, fcn)
            b = uibutton(parent, 'push', 'Text', txt, 'ButtonPushedFcn', fcn);
            b.Layout.Row = row;  b.Layout.Column = col;
        end

        function buildScene(app, here)
            ax = app.Ax;  hold(ax, 'on');  axis(ax, 'equal');  grid(ax, 'on');
            view(ax, -35, 25);  axis(ax, [-0.6 0.8 -0.7 0.7 0 1.2]);
            xlabel(ax, 'x [m]');  ylabel(ax, 'y [m]');  zlabel(ax, 'z [m]');
            app.Parts  = load_arm_mesh(fullfile(here, '..', 'simulation_1st', 'arm6_matlab.stl'), app.p);
            app.T0home = arm_fk(zeros(1,5), app.p.arm);
            for b = 1:numel(app.Parts)
                h = patch(ax, 'Vertices', app.Parts(b).V, 'Faces', app.Parts(b).F, ...
                          'FaceColor', app.Parts(b).color, 'EdgeColor', 'none', 'FaceAlpha', 0.5);
                if b == 1, app.Patches = h; else, app.Patches(b) = h; end
            end
            [app.Rr, app.Th] = meshgrid(linspace(0, app.p.R, 8), linspace(0, 2*pi, 37));
            app.Shape = besselj(1, app.m.k1*app.Rr) / besselj(1, app.p.xi1);
            app.Surf  = surf(ax, app.Rr, app.Rr, app.Rr, 'FaceColor', [0.2 0.5 0.9], 'EdgeColor', 'none');
            camlight(ax, 'headlight');  lighting(ax, 'gouraud');
            app.drawArm(zeros(1,5), [0 0]);
        end

        function readModel(app)
            % start the panel from what the model currently has
            for k = 1:4
                v = str2double(get_param([app.mdl '/Setpoints/' app.Joints{k,2}], 'Value'));
                v = min(max(v, app.Joints{k,3}(1)), app.Joints{k,3}(2));
                app.Sliders(k).Value = v;  app.Fields(k).Value = v;
            end
            app.syncXYZ();
            app.ZVDSwitch.Value  = app.onOff(str2double(get_param([app.mdl '/Constant'], 'Value')) > 0);
            app.TiltSwitch.Value = app.onOff(str2double(get_param([app.mdl '/Tilt/kTilt (1 on, 0 off)'], 'Gain')) > 0);
            app.LockSwitch.Value = app.onOff(str2double(get_param([app.mdl '/Setpoints/Lock pour'], 'Value')) == 0);  % 0 = locked
            app.onLock();
        end

        function s = onOff(~, tf)
            if tf, s = 'On'; else, s = 'Off'; end
        end
    end
end
