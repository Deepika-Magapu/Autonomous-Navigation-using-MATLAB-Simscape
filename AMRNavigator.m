classdef AMRNavigator < handle
%AMRNAVIGATOR  Lidar-based autonomous navigation for the OMRON AMR.
%   Runs inside the Simscape model through amr_nav_sfun (one call per
%   controller sample).  Each step it:
%     1. reads the chassis pose MEASURED from the Simscape planar joint,
%     2. fires a 360-beam 2-D lidar at the room (walls/boxes/cylinders),
%     3. fuses the scan into a probabilistic occupancy grid (live map),
%     4. replans an A* path on the inflated grid (unknown = traversable),
%     5. follows the path with pure pursuit + lidar-based braking/stopping,
%     6. outputs chassis X, Y, yaw and both wheel angles back to Simscape,
%     7. refreshes the live figure: map, robot-eye 3-D view, lidar, speed.
%   The robot does NOT know the obstacles in advance - it only knows what
%   its lidar has seen so far.

    properties
        cfg; goal; show
        ref                     % commanded pose [x y heading] (heading unwrapped)
        pose                    % measured pose  [x y heading]
        v = 0; w = 0            % current commanded body velocities
        wheel = [0 0]           % joint angles [right(Revolute) left(Revolute1)] [rad]
        map                     % occupancyMap (Navigation Toolbox)
        blocked                 % inflated logical grid used by the planner
        path = zeros(0,2); pathIdx = 1
        lastPlan = -inf; forceReplan = true
        k = 0; t = 0
        done = false; reached = false; stopReq = false
        status = 'starting'
        ranges; angles
        rects; cyl
        Xc; Yc                  % cell-centre coordinates of the grid
        measSpeed = 0; minClear = inf
        log
        fig; ax; h
        drawTimer; drawCost = 0; wall0
    end

    methods
        %% ------------------------------------------------------------------
        function obj = AMRNavigator(cfg, goal, show, wheel0)
            obj.cfg = cfg; obj.goal = goal(:)'; obj.show = show;
            obj.wheel = wheel0(:)';
            obj.angles = cfg.lidarAngles(:);
            obj.ranges = inf(size(obj.angles));
            b = cfg.boxes;
            obj.rects = [b(:,1)-b(:,3)/2, b(:,1)+b(:,3)/2, b(:,2)-b(:,4)/2, b(:,2)+b(:,4)/2];
            obj.cyl = cfg.cylinders;
            L = cfg.worldLimits; res = cfg.mapResolution;
            obj.map = occupancyMap(diff(L(1,:)), diff(L(2,:)), res);
            obj.map.GridLocationInWorld = [L(1,1) L(2,1)];
            nx = round(diff(L(1,:))*res); ny = round(diff(L(2,:))*res);
            xc = L(1,1) + ((1:nx)-0.5)/res;            % columns -> x
            yc = L(2,2) - ((1:ny)-0.5)/res;            % rows (top first) -> y
            [obj.Xc, obj.Yc] = meshgrid(xc, yc);
            obj.blocked = false(ny, nx);
            obj.ref  = cfg.startPose;
            obj.pose = cfg.startPose;
            obj.log = struct('t',[],'cmdPose',[],'measPose',[],'v',[],'w',[], ...
                'measSpeed',[],'minClear',[],'wall',[],'goal',obj.goal);
            obj.drawTimer = tic; obj.wall0 = tic;
            if obj.show, obj.initFigure(); end
        end

        %% ------------------------------------------------------------------
        function y = output(obj)
            % [X Y chassisYaw wheelRight wheelLeft done] for the Simscape plant.
            % The CAD chassis' nose points along its local -X axis, so the
            % planar-joint yaw is heading - pi.
            y = [obj.ref(1); obj.ref(2); obj.ref(3)-pi; obj.wheel(1); obj.wheel(2); double(obj.done)];
        end

        %% ------------------------------------------------------------------
        function step(obj, meas)
            c = obj.cfg; Ts = c.Ts;
            obj.k = obj.k + 1; obj.t = (obj.k-1)*Ts;
            sentPose = obj.ref;            % the pose Simscape is currently tracking

            % ---- 1. measured pose from Simscape ---------------------------
            pm = [meas(1) meas(2) wrap(meas(3)+pi)];
            if any(~isfinite(pm)) || norm(pm(1:2)-obj.ref(1:2)) > 0.3
                pm = [obj.ref(1:2) wrap(obj.ref(3))];   % sensor not valid yet
            end
            if obj.k > 1, obj.measSpeed = norm(pm(1:2)-obj.pose(1:2))/Ts; end
            obj.pose = pm;

            % ---- 2+3. lidar scan and occupancy-grid update ----------------
            obj.ranges = obj.scan(obj.pose);
            o = obj.lidarOrigin(obj.pose);
            r = obj.ranges; r(~isfinite(r)) = c.lidarMaxRange + 1;   % "no return"
            insertRay(obj.map, [o obj.pose(3)], r, obj.angles, c.lidarMaxRange);

            % ---- 4. replanning ---------------------------------------------
            if ~obj.reached && (obj.forceReplan || obj.t - obj.lastPlan >= c.replanEvery)
                obj.replan();
            end

            % ---- 5. control ------------------------------------------------
            [vd, wd] = obj.control();
            if obj.stopReq, vd = 0; wd = 0; obj.status = 'stopped by user'; end
            brake = vd < obj.v;
            aLin = c.maxAccel * (1 + 1.5*brake);         % brake harder than accelerate
            obj.v = approach(obj.v, vd, aLin*Ts);
            obj.w = approach(obj.w, wd, c.maxYawAccel*Ts);
            % wheel-motor saturation (keeps the turning radius)
            wr = -(obj.v + c.trackWidth/2*obj.w)/c.wheelRadius;   % right wheel joint
            wl =  (obj.v - c.trackWidth/2*obj.w)/c.wheelRadius;   % left  wheel joint
            s = min(1, c.maxWheelRate/max([abs(wr) abs(wl) eps]));
            obj.v = obj.v*s; obj.w = obj.w*s; wr = wr*s; wl = wl*s;

            % ---- 6. integrate the commanded pose (exact unicycle) ----------
            hd = obj.ref(3); dth = obj.w*Ts;
            if abs(obj.w) > 1e-6
                obj.ref(1) = obj.ref(1) + obj.v/obj.w*(sin(hd+dth)-sin(hd));
                obj.ref(2) = obj.ref(2) - obj.v/obj.w*(cos(hd+dth)-cos(hd));
            else
                obj.ref(1) = obj.ref(1) + obj.v*Ts*cos(hd);
                obj.ref(2) = obj.ref(2) + obj.v*Ts*sin(hd);
            end
            obj.ref(3) = hd + dth;
            obj.wheel = obj.wheel + [wr wl]*Ts;

            if (obj.reached && c.stopAtGoal && abs(obj.v) < 1e-3 && abs(obj.w) < 1e-3) ...
                    || (obj.stopReq && abs(obj.v) < 1e-3)
                obj.done = true;
            end

            % ---- logging ---------------------------------------------------
            L = obj.log;
            L.t(end+1,1) = obj.t;           L.cmdPose(end+1,:) = sentPose;
            L.measPose(end+1,:) = obj.pose; L.v(end+1,1) = obj.v; L.w(end+1,1) = obj.w;
            L.measSpeed(end+1,1) = obj.measSpeed; L.minClear(end+1,1) = obj.minClear; if obj.k == 1, obj.wall0 = tic; end
            L.wall(end+1,1) = toc(obj.wall0);
            obj.log = L;

            % ---- 7. live figure + real-time pacing ---------------------
            % The simulation is paced here (once per controller step) instead
            % of by Simulink, whose per-solver-step pacing runs slower than
            % real time.  Frames are drawn in the spare time of each step;
            % if the PC is too slow, frames are skipped (min ~2 fps).
            if obj.k == 1, obj.wall0 = tic; end
            paced = c.pacingRate > 0 && isfinite(c.pacingRate);
            slack = inf;
            if paced, slack = obj.t/c.pacingRate - toc(obj.wall0); end
            sinceDraw = toc(obj.drawTimer);
            if obj.show && (obj.done || (sinceDraw >= 1/c.maxFps && ...
                    (slack > 0.8*obj.drawCost || sinceDraw > 0.5)))
                t0 = tic; obj.draw(); obj.drawCost = toc(t0); obj.drawTimer = tic;
            end
            if paced
                slack = obj.t/c.pacingRate - toc(obj.wall0);
                if slack > 0.002, pause(slack); end
            end
        end

        %% ------------------------------------------------------------------
        function finish(obj)
            L = obj.log; L.goal = obj.goal; L.reached = obj.reached;
            L.occupancy = getOccupancy(obj.map); L.path = obj.path;
            L.status = obj.status;
            if ~isempty(L.measPose)
                L.distanceTravelled = sum(vecnorm(diff(L.measPose(:,1:2)),2,2));
            else
                L.distanceTravelled = 0;
            end
            assignin('base','amr_log',L);
            assignin('base','amr_map',copy(obj.map));
            if isempty(L.t), return; end
            fprintf(['\n==== AMR run finished ====\n  status        : %s\n' ...
                '  goal          : [%.2f %.2f]   reached: %d\n' ...
                '  final pose    : [%.2f %.2f]  heading %.0f deg\n' ...
                '  distance      : %.2f m in %.1f s  (avg %.2f m/s, peak %.2f m/s)\n' ...
                '  min clearance : %.2f m to nearest obstacle\n' ...
                '  results in workspace: amr_log, amr_map\n'], ...
                obj.status, obj.goal, obj.reached, L.measPose(end,1:2), ...
                rad2deg(L.measPose(end,3)), L.distanceTravelled, L.t(end), ...
                L.distanceTravelled/max(L.t(end),eps), max(L.measSpeed), min(L.minClear));
            if obj.show && isgraphics(obj.fig)
                obj.draw();
            end
        end
    end

    %% ====================================================================
    methods (Access = private)
        function o = lidarOrigin(obj, p)
            o = p(1:2) + obj.cfg.lidarOffset*[cos(p(3)) sin(p(3))];
        end

        function r = scan(obj, p)
            % Ray-cast every beam against boxes (slab test) and cylinders.
            c = obj.cfg; o = obj.lidarOrigin(p);
            a = p(3) + obj.angles; dx = cos(a); dy = sin(a);
            R = obj.rects;
            tx1 = (R(:,1)' - o(1))./dx;  tx2 = (R(:,2)' - o(1))./dx;
            ty1 = (R(:,3)' - o(2))./dy;  ty2 = (R(:,4)' - o(2))./dy;
            tmin = max(min(tx1,tx2), min(ty1,ty2));
            tmax = min(max(tx1,tx2), max(ty1,ty2));
            hit  = tmax >= max(tmin,0);
            tb = max(tmin,0); tb(~hit | isnan(tb)) = inf;
            r = min(tb,[],2);
            if ~isempty(obj.cyl)
                C = obj.cyl;
                fx = o(1) - C(:,1)'; fy = o(2) - C(:,2)';
                bq = dx.*fx + dy.*fy;
                cq = fx.^2 + fy.^2 - C(:,3)'.^2;
                disc = bq.^2 - cq;
                tc = -bq - sqrt(max(disc,0));
                tc(disc < 0 | tc < 0) = inf;
                r = min(r, min(tc,[],2));
            end
            fin = isfinite(r);
            r(fin) = r(fin) + c.lidarNoise*randn(nnz(fin),1);
            r(r > c.lidarMaxRange) = inf;
        end

        function replan(obj)
            c = obj.cfg;
            obj.lastPlan = obj.t; obj.forceReplan = false;
            occ = getOccupancy(obj.map) > c.occThreshold;
            % normal clearance first; squeeze through with a thin margin
            % only when no other route exists
            for margin = [c.safetyMargin c.minMargin]
                if obj.tryPlan(occ, c.robotRadius + margin), return; end
            end
        end

        function ok = tryPlan(obj, occ, inflR)
            c = obj.cfg; res = c.mapResolution; L = c.worldLimits; ok = false;
            bm = binaryOccupancyMap(occ, res);
            bm.GridLocationInWorld = [L(1,1) L(2,1)];
            inflate(bm, inflR);
            B = getOccupancy(bm) > 0.5;
            % The cells right around the robot are only "inflated", never
            % really occupied - free them so the robot can always leave.
            near = hypot(obj.Xc-obj.pose(1), obj.Yc-obj.pose(2)) < inflR;
            B(near & ~occ) = false;
            obj.blocked = B;
            g = obj.goal;
            gi = obj.toCell(g);
            if B(gi(1),gi(2))
                free = find(~B);
                [dmin, j] = min(hypot(obj.Xc(free)-g(1), obj.Yc(free)-g(2)));
                if dmin > 0.6
                    obj.path = zeros(0,2);
                    obj.status = 'goal is inside an obstacle - pick another point';
                    return
                end
                g = [obj.Xc(free(j)) obj.Yc(free(j))];
            end
            bm2 = binaryOccupancyMap(B, res);
            bm2.GridLocationInWorld = [L(1,1) L(2,1)];
            p = [];
            ws = warning('off','all');
            try
                planner = plannerAStarGrid(bm2);
                p = plan(planner, obj.toCell(obj.pose(1:2)), obj.toCell(g));
            catch
            end
            warning(ws);
            if isempty(p)
                obj.path = zeros(0,2);
                obj.status = 'no route in current map - scanning';
                return
            end
            xy = [obj.Xc(sub2ind(size(B),p(:,1),p(:,2))), obj.Yc(sub2ind(size(B),p(:,1),p(:,2)))];
            xy(1,:) = obj.pose(1:2); xy(end,:) = g;
            obj.path = obj.shortcut(xy, B);
            obj.pathIdx = 1;
            obj.status = 'following path';
            ok = true;
        end

        function out = shortcut(obj, p, B)
            % Remove grid staircase: keep only points with line-of-sight.
            n = size(p,1); if n < 3, out = p; return; end
            out = p(1,:); i = 1;
            while i < n
                j = min(n, i+80);
                while j > i+1 && ~obj.segmentFree(p(i,:), p(j,:), B), j = j-1; end
                out(end+1,:) = p(j,:); %#ok<AGROW>
                i = j;
            end
            % densify so pure pursuit has points to look ahead to
            d = [];
            for k = 1:size(out,1)-1
                m = max(2, ceil(norm(out(k+1,:)-out(k,:))/0.1));
                s = linspace(0,1,m)'; s(end) = [];
                d = [d; out(k,:) + s.*(out(k+1,:)-out(k,:))]; %#ok<AGROW>
            end
            out = [d; out(end,:)];
        end

        function ok = segmentFree(obj, a, b, B)
            n = max(2, ceil(norm(b-a)/0.05));
            s = linspace(0,1,n)';
            q = a + s.*(b-a);
            ij = obj.toCell(q);
            ok = ~any(B(sub2ind(size(B), ij(:,1), ij(:,2))));
        end

        function ij = toCell(obj, xy)
            c = obj.cfg; L = c.worldLimits; res = c.mapResolution; sz = size(obj.Xc);
            col = floor((xy(:,1)-L(1,1))*res) + 1;
            row = floor((L(2,2)-xy(:,2))*res) + 1;
            ij = [min(max(row,1),sz(1)), min(max(col,1),sz(2))];
        end

        function [vd, wd] = control(obj)
            c = obj.cfg; p = obj.pose;
            % lidar points in the robot frame (x forward, y left)
            fin = isfinite(obj.ranges);
            px = c.lidarOffset + obj.ranges(fin).*cos(obj.angles(fin));
            py = obj.ranges(fin).*sin(obj.angles(fin));
            if isempty(px), obj.minClear = inf; else
                obj.minClear = min(hypot(px,py)) - c.robotRadius; end
            dist = norm(obj.goal - p(1:2));
            if dist < c.goalTolerance || obj.reached
                if ~obj.reached
                    obj.reached = true;
                    obj.status = sprintf('GOAL REACHED (%.2f m off)', dist);
                end
                vd = 0; wd = 0; return
            end
            if isempty(obj.path)
                vd = 0; wd = 0.9;               % turn on the spot to look around
                return
            end
            % closest point ahead on the path
            n = size(obj.path,1);
            idx = obj.pathIdx:min(n, obj.pathIdx+60);
            [~, j] = min(hypot(obj.path(idx,1)-p(1), obj.path(idx,2)-p(2)));
            obj.pathIdx = idx(j);
            Ld = c.lookAheadMin + c.lookAheadGain*abs(obj.v);
            target = obj.path(end,:);
            for k = obj.pathIdx:n
                if norm(obj.path(k,:) - p(1:2)) >= Ld, target = obj.path(k,:); break; end
            end
            alpha = wrap(atan2(target(2)-p(2), target(1)-p(1)) - p(3));
            if abs(alpha) > deg2rad(55)
                vd = 0;                                    % rotate in place first
                wd = sign(alpha)*min(c.maxYawRate, 2.5*abs(alpha));
            else
                kappa = 2*sin(alpha)/Ld;
                vd = c.maxSpeed*max(0.35, cos(alpha));
                if abs(kappa)*vd > c.maxYawRate, vd = c.maxYawRate/abs(kappa); end
                wd = kappa*vd;
            end
            % smooth stop at the goal
            vd = min(vd, sqrt(2*0.8*c.maxAccel*max(dist-0.5*c.goalTolerance,0)) + 0.03);
            % ---- obstacle-aware speed using the live lidar ----------------
            % Sweep the robot circle along the arc it is about to drive and
            % find how far it can go before touching a lidar point.
            if vd > 0 && ~isempty(px)
                aBrake = 2.5*c.maxAccel;
                horizon = max(c.slowDistance, vd^2/(2*aBrake) + c.stopDistance);
                kap = wd/max(vd,1e-3);
                s = (0.05:0.05:horizon)';
                if abs(kap) < 1e-3
                    ax_ = s; ay_ = 0*s;
                else
                    ax_ = sin(kap*s)/kap; ay_ = (1-cos(kap*s))/kap;
                end
                near = hypot(px,py) < horizon + c.robotRadius + 0.1;
                qx = px(near); qy = py(near);
                sHit = inf;
                if ~isempty(qx)
                    D = hypot(ax_ - qx', ay_ - qy');            % arc samples x points
                    first = find(any(D < c.robotRadius + 0.01, 2), 1);
                    if ~isempty(first), sHit = s(first); end
                end
                free = sHit - c.stopDistance;                   % usable distance
                if free <= 0
                    vd = 0; obj.forceReplan = true;
                    obj.status = 'obstacle on course - stopping & replanning';
                    % turning on the spot is safe for a round footprint
                    if abs(wd) < 0.4, wd = 0.9*sign(alpha + eps); end
                else
                    vd = min(vd, sqrt(2*aBrake*free));
                    if sHit < c.slowDistance
                        vd = vd*max(0.4, sHit/c.slowDistance);
                    end
                    wd = kap*vd;
                end
            end
        end

        %% ---------------- live figure -----------------------------------
        function initFigure(obj)
            c = obj.cfg; L = c.worldLimits;
            obj.fig = figure('Name','OMRON AMR - live lidar navigation','NumberTitle','off', ...
                'Color','w','Position',[30 50 1520 840],'ToolBar','none','MenuBar','none');
            obj.fig.CloseRequestFcn = @(f,~) obj.onClose(f);
            % fixed panels: no automatic re-layout while the robot moves, and
            % every view is clipped to its own panel
            pMap  = uipanel(obj.fig,'Position',[0.00 0.00 0.47 1.00],'BackgroundColor','w','BorderType','none');
            pPov  = uipanel(obj.fig,'Position',[0.47 0.46 0.53 0.54],'BackgroundColor',[0.72 0.85 0.98],'BorderType','none');
            pScan = uipanel(obj.fig,'Position',[0.47 0.00 0.25 0.46],'BackgroundColor','w','BorderType','none');
            pTel  = uipanel(obj.fig,'Position',[0.72 0.00 0.28 0.46],'BackgroundColor','w','BorderType','none');
            mk = @(parent,pos) axes(parent,'Units','normalized','Position',pos, ...
                'PositionConstraint','innerposition','NextPlot','add');

            % ---------------- occupancy grid ---------------------------
            ax = mk(pMap,[0.10 0.07 0.86 0.84]); obj.ax.map = ax;
            xc = obj.Xc(1,:); yc = flipud(obj.Yc(:,1));
            obj.h.map = imagesc(ax, xc, yc, 0.5*ones(size(obj.Xc)));
            orange = cat(3, ones(size(obj.Xc)), 0.55*ones(size(obj.Xc)), 0.1*ones(size(obj.Xc)));
            obj.h.blocked = image(ax, xc, yc, orange, 'AlphaData', zeros(size(obj.Xc)));
            set(ax,'YDir','normal','Layer','top'); colormap(ax, flipud(gray(256))); clim(ax,[0 1]);
            axis(ax,'equal'); axis(ax,[L(1,:) L(2,:)]); grid(ax,'on');
            obj.h.path  = plot(ax,nan,nan,'-','Color',[0 0.35 1],'LineWidth',2.2);
            obj.h.trail = plot(ax,nan,nan,'-','Color',[0 0.75 0.85],'LineWidth',2);
            obj.h.hits  = plot(ax,nan,nan,'.','Color',[0.9 0.1 0.1],'MarkerSize',6);
            hs = plot(ax,c.startPose(1),c.startPose(2),'o','MarkerSize',9, ...
                'MarkerFaceColor',[0.1 0.7 0.2],'MarkerEdgeColor','k');
            obj.h.goal  = plot(ax,obj.goal(1),obj.goal(2),'p','MarkerSize',18, ...
                'MarkerFaceColor',[1 0.15 0.15],'MarkerEdgeColor','k');
            obj.h.body  = patch(ax,nan,nan,[0.15 0.45 0.9],'EdgeColor','k','LineWidth',1.2);
            obj.h.nose  = plot(ax,nan,nan,'k-','LineWidth',2);
            set([obj.h.blocked obj.h.path obj.h.trail obj.h.hits hs obj.h.goal obj.h.body obj.h.nose],'HitTest','off');
            obj.h.map.ButtonDownFcn = @(~,e) obj.onMapClick(e);
            xlabel(ax,'World X [m]'); ylabel(ax,'World Y [m]');
            obj.h.mapTitle = title(ax,'Live occupancy grid');
            uicontrol(pMap,'Style','text','Units','normalized','Position',[0.17 0.955 0.82 0.04], ...
                'BackgroundColor','w','FontSize',9,'String', ...
                'white = free  |  black = obstacle  |  grey = unknown  |  orange = keep-out zone  |  CLICK the map = new goal');

            % ---------------- robot-eye 3-D view ------------------------
            ax = mk(pPov,[0 0 1 1]); obj.ax.pov = ax;
            obj.buildScene(ax);
            obj.h.povPath = plot3(ax,nan,nan,nan,'-','Color',[0 0.35 1],'LineWidth',4);
            obj.h.povHits = plot3(ax,nan,nan,nan,'.','Color',[1 0 0],'MarkerSize',10);
            obj.h.povGoal = plot3(ax,[obj.goal(1) obj.goal(1)],[obj.goal(2) obj.goal(2)], ...
                [c.floorTopZ 1.2],'-','Color',[0.1 0.8 0.2],'LineWidth',6);
            axis(ax,'off'); daspect(ax,[1 1 1]);
            set(ax,'XLim',L(1,:),'YLim',L(2,:),'ZLim',[-0.2 2],'Clipping','off', ...
                'Projection','perspective','CameraViewAngle',70,'CameraUpVector',[0 0 1]);
            obj.h.povTitle = uicontrol(pPov,'Style','text','Units','normalized', ...
                'Position',[0 0.93 1 0.07],'BackgroundColor',[0.1 0.1 0.1], ...
                'ForegroundColor','w','FontSize',10,'FontWeight','bold','String','Robot point of view');

            % ---------------- lidar scan in robot frame ------------------
            ax = mk(pScan,[0.16 0.13 0.80 0.76]); obj.ax.scan = ax;
            obj.h.scan = scatter(ax,nan,nan,8,nan,'filled');
            th = linspace(0,2*pi,60);
            fill(ax,c.robotRadius*cos(th),c.robotRadius*sin(th),[0.15 0.45 0.9],'FaceAlpha',0.5);
            plot(ax,(c.robotRadius+c.stopDistance)*cos(th),(c.robotRadius+c.stopDistance)*sin(th),'r--');
            plot(ax,[0 0],[0 0.6],'k-','LineWidth',2);
            axis(ax,'equal'); grid(ax,'on'); xlim(ax,[-5 5]); ylim(ax,[-5 5]);
            colormap(ax,turbo); clim(ax,[0 c.lidarMaxRange]);
            xlabel(ax,'left  <-  [m]  ->  right'); ylabel(ax,'forward [m]');
            title(ax,'LiDAR scan (robot frame, nose up)');
            ax.XDir = 'reverse';

            % ---------------- speed / telemetry --------------------------
            ax = mk(pTel,[0.13 0.13 0.83 0.76]); obj.ax.tel = ax; grid(ax,'on');
            obj.h.vCmd  = plot(ax,nan,nan,'-','Color',[0 0.35 1],'LineWidth',1.5);
            obj.h.vMeas = plot(ax,nan,nan,'-','Color',[0.9 0.4 0],'LineWidth',1.2);
            obj.h.clr   = plot(ax,nan,nan,':','Color',[0.4 0.4 0.4],'LineWidth',1.2);
            ylim(ax,[0 max(2,c.maxSpeed*1.3)]); xlim(ax,[0 30]); xlabel(ax,'time [s]');
            legend(ax,{'commanded speed [m/s]','measured (Simscape) [m/s]','obstacle clearance [m]'}, ...
                'Location','northwest','FontSize',7,'AutoUpdate','off');
            obj.h.telTitle = title(ax,'Telemetry');

            for a = [obj.ax.map obj.ax.pov obj.ax.scan obj.ax.tel]
                a.Toolbar.Visible = 'off'; disableDefaultInteractivity(a);
            end
            uicontrol(obj.fig,'Style','pushbutton','String','STOP robot','FontWeight','bold', ...
                'BackgroundColor',[1 0.55 0.55],'Units','normalized','Position',[0.005 0.955 0.07 0.04], ...
                'Callback',@(~,~) obj.requestStop());
            drawnow;
        end

        function buildScene(obj, ax)
            % Ground-truth room rendered for the robot camera. Shading is
            % baked into the face colours (no scene lights = fast redraw).
            c = obj.cfg; L = c.worldLimits; z0 = c.floorTopZ;
            set(ax,'Color',[0.72 0.85 0.98]);
            patch(ax,'XData',L(1,[1 2 2 1]),'YData',L(2,[1 1 2 2]),'ZData',z0*[1 1 1 1], ...
                'FaceColor',[0.85 0.85 0.83],'EdgeColor','none');
            g = (L(1,1):0.5:L(1,2))'; n = numel(g); nanv = nan(n,1);
            gx = [g g nanv]'; gy = [repmat(L(2,:),n,1) nanv]';
            plot3(ax,[gx(:); gy(:)],[gy(:); gx(:)],(z0+0.002)*ones(2*numel(gx),1),'Color',[0.62 0.62 0.62]);
            F = [1 2 3 4;5 6 7 8;1 2 6 5;2 3 7 6;3 4 8 7;4 1 5 8];
            shade = [0.45 1.00 0.72 0.88 0.62 0.80]';
            for k = 1:size(c.boxes,1)
                b = c.boxes(k,:); x = b(1)+[-1 1 1 -1]*b(3)/2; y = b(2)+[-1 -1 1 1]*b(4)/2;
                V = [x' y' z0*ones(4,1); x' y' (z0+b(5))*ones(4,1)];
                patch(ax,'Vertices',V,'Faces',F,'FaceVertexCData',shade*boxColor(c.boxNames{k}), ...
                    'FaceColor','flat','EdgeColor',[0.2 0.2 0.2]);
            end
            for k = 1:size(c.cylinders,1)
                q = c.cylinders(k,:); [X,Y,Z] = cylinder(q(3),28);
                th = atan2(Y,X); s = 0.62 + 0.38*max(0,cos(th - pi/4));
                C = cat(3, 0.95*s, 0.75*s, 0.10*s);
                surf(ax,X+q(1),Y+q(2),z0+Z*q(4),C,'EdgeColor','none','FaceColor','interp');
                th = linspace(0,2*pi,28);
                patch(ax,q(1)+q(3)*cos(th),q(2)+q(3)*sin(th),(z0+q(4))*ones(size(th)), ...
                    [1 0.85 0.3],'EdgeColor','none');
            end
        end

        function draw(obj)
            if ~isgraphics(obj.fig), return; end
            c = obj.cfg; p = obj.pose;
            set(obj.h.map,'CData',flipud(getOccupancy(obj.map)));
            set(obj.h.blocked,'AlphaData',0.30*flipud(double(obj.blocked)));
            set(obj.h.path,'XData',obj.path(:,1),'YData',obj.path(:,2));
            set(obj.h.trail,'XData',obj.log.measPose(:,1),'YData',obj.log.measPose(:,2));
            set(obj.h.goal,'XData',obj.goal(1),'YData',obj.goal(2));
            fin = isfinite(obj.ranges); o = obj.lidarOrigin(p);
            a = p(3) + obj.angles(fin); r = obj.ranges(fin);
            hx = o(1) + r.*cos(a); hy = o(2) + r.*sin(a);
            set(obj.h.hits,'XData',hx,'YData',hy);
            body = [0.33 0; 0.25 0.23; -0.30 0.23; -0.30 -0.23; 0.25 -0.23];
            Rm = [cos(p(3)) -sin(p(3)); sin(p(3)) cos(p(3))];
            bw = body*Rm' + p(1:2);
            set(obj.h.body,'XData',bw(:,1),'YData',bw(:,2));
            set(obj.h.nose,'XData',p(1)+[0 0.5*cos(p(3))],'YData',p(2)+[0 0.5*sin(p(3))]);
            obj.h.mapTitle.String = sprintf('Live occupancy grid    t = %5.1f s    speed %.2f m/s', ...
                obj.t, obj.measSpeed);

            % robot-eye view: camera on the robot nose, looking forward
            ax = obj.ax.pov; zc = c.floorTopZ + c.cameraHeight;
            fwd = [cos(p(3)) sin(p(3))];
            ax.CameraPosition = [p(1:2) + 0.15*fwd, zc];
            ax.CameraTarget   = [p(1:2) + 3*fwd, c.floorTopZ + 0.25];
            set(obj.h.povPath,'XData',obj.path(:,1),'YData',obj.path(:,2), ...
                'ZData',(c.floorTopZ+0.01)*ones(size(obj.path,1),1));
            set(obj.h.povHits,'XData',hx,'YData',hy,'ZData',(c.floorTopZ+c.lidarHeight)*ones(size(hx)));
            set(obj.h.povGoal,'XData',obj.goal([1 1]),'YData',obj.goal([2 2]));
            obj.h.povTitle.String = sprintf('ROBOT POINT OF VIEW   heading %4.0f%s   |   %s', ...
                rad2deg(p(3)), char(176), upper(obj.status));

            % lidar view (robot frame)
            ra = obj.angles(fin);
            set(obj.h.scan,'XData',r.*sin(ra),'YData',c.lidarOffset + r.*cos(ra),'CData',r);

            % telemetry
            t = obj.log.t;
            set(obj.h.vCmd,'XData',t,'YData',obj.log.v);
            set(obj.h.vMeas,'XData',t,'YData',obj.log.measSpeed);
            set(obj.h.clr,'XData',t,'YData',min(obj.log.minClear,3));
            if obj.t > 30, obj.ax.tel.XLim = [obj.t-30 obj.t]; end
            obj.h.telTitle.String = sprintf('v %.2f m/s   \\omega %.2f rad/s   to goal %.2f m   clearance %.2f m', ...
                obj.v, obj.w, norm(obj.goal-p(1:2)), obj.minClear);
            drawnow limitrate;
        end

        function onMapClick(obj, e)
            xy = e.IntersectionPoint(1:2);
            if AMRNavigator.isFreePoint(obj.cfg, xy)
                obj.goal = xy; obj.reached = false; obj.done = false;
                obj.forceReplan = true; obj.status = 'new goal received';
                obj.log.goal(end+1,:) = xy;
                fprintf('New goal from map click: [%.2f %.2f]\n', xy);
            else
                fprintf('Clicked point [%.2f %.2f] is too close to an obstacle - ignored.\n', xy);
            end
        end

        function requestStop(obj), obj.stopReq = true; end
        function onClose(obj, f), obj.stopReq = true; delete(f); end
    end

    methods (Static)
        function ok = isFreePoint(cfg, xy)
            % True if the robot (plus a small margin) fits at xy.
            rr = cfg.robotRadius + 0.05; L = cfg.worldLimits;
            ok = xy(1) > L(1,1)+rr && xy(1) < L(1,2)-rr && xy(2) > L(2,1)+rr && xy(2) < L(2,2)-rr;
            if ~ok, return; end
            b = cfg.boxes;
            qx = min(max(xy(1), b(:,1)-b(:,3)/2), b(:,1)+b(:,3)/2);
            qy = min(max(xy(2), b(:,2)-b(:,4)/2), b(:,2)+b(:,4)/2);
            if any(hypot(xy(1)-qx, xy(2)-qy) < rr), ok = false; return; end
            C = cfg.cylinders;
            if ~isempty(C) && any(hypot(xy(1)-C(:,1), xy(2)-C(:,2)) < rr + C(:,3)), ok = false; end
        end
    end
end

function a = wrap(a), a = atan2(sin(a), cos(a)); end
function v = approach(cur, tgt, dmax), v = cur + min(max(tgt-cur,-dmax),dmax); end
function col = boxColor(name)
    if startsWith(name,'Wall') || startsWith(name,'Part'), col = [0.80 0.36 0.22];
    elseif startsWith(name,'Shelf'), col = [0.25 0.45 0.80];
    elseif startsWith(name,'Table'), col = [0.55 0.38 0.25];
    else, col = [0.85 0.62 0.30];
    end
end
