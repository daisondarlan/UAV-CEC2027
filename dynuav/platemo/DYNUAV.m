classdef DYNUAV < PROBLEM
% <2026> <multi> <real> <constrained> <dynamic>
% Dynamic 3-D UAV path-planning benchmark for PlatEMO
% terrain   --- 1 --- 1 city, 2 suburban, 3 mountain
% severity  --- 2 --- 1 low, 2 medium, 3 high
% frequency --- 2 --- 1 slow, 2 medium, 3 fast
% samples   --- 101 --- Number of samples on the decoded B-spline
% nCtrl     ---   0 --- Control points override (0 = instance default, 9)
%
% The benchmark follows PlatEMO's dynamic-problem convention: one environment
% state is held for "taut" generations, and the current state is a function of
% Problem.FE. Stock dynamic algorithms (DNSGA-II, AE-NSGA-II, CGLP, etc.) can
% therefore detect changes by re-evaluating solutions without any custom
% algorithm code.
%
% Each decision vector contains two terminal-leg top altitudes plus the
% genuine 3-D coordinates of the n-2 interior EN-ROUTE B-spline controls.
% The fixed low start/goal are connected to the en-route spline by explicit
% vertical VTOL legs.
%
% Objectives:
%   f1  3-D path length
%   f2  mean absolute altitude
%   f3  dynamic-obstacle risk
%
% Aggregated constraints (<=0 feasible):
%   c1 terrain + safeH clearance
%   c2 local terrain-relative max_agl flight ceiling (high-resolution envelope check)
%   c3 no penetration of a dynamic obstacle
%   c4 minimum horizontal internal turn angle
%   c5 maximum en-route climb angle (terminal vertical legs use the stored
%      terminal climb limit)
%
% This is the PlatEMO-compatible full-mission dynamic-replanning track. A
% receding-horizon simulator in which the executed UAV position changes the
% next start state is intentionally separate: coupling the environment to an
% algorithm's chosen trajectory would make stock dynamic algorithms solve
% different state sequences and damage benchmark comparability.

    properties
        data
        instanceFile
        taut
        envStates
        pathSamples
        staticConstraintSamples
        envelopeConstraintSamples
        metricRef
        constraintScale
        staticSeedAnchors
        fixedTime = []
    end

    methods
        function Setting(obj)
            [terrainID,severityID,frequencyID,obj.pathSamples,nCtrlOverride] = ...
                obj.ParameterSet(1,2,2,101,0);

            terrainID   = max(1,min(3,round(terrainID)));
            severityID  = max(1,min(3,round(severityID)));
            frequencyID = max(1,min(3,round(frequencyID)));
            obj.pathSamples = max(21,round(obj.pathSamples));
            nCtrlOverride = round(nCtrlOverride);
            % Hard dynamic collision uses a fixed dense grid, while the
            % static terrain/AGL envelope uses a still denser grid. A 1001-
            % point mountain check was observed to miss an 8.4 cm local AGL
            % exceedance that appeared at 10001 points. Keep these resolutions
            % separate so C1/C2/C5 gain numerical robustness without making
            % every moving-obstacle clearance loop 10x larger.
            obj.staticConstraintSamples = max(1001,obj.pathSamples);
            obj.envelopeConstraintSamples = max(10001,obj.pathSamples);

            terrDir = {'city','suburban','mountain'};
            prefix  = {'c','s','m'};
            sevName = {'lo','md','hi'};
            freqName = {'slow','med','fast'};

            root = getenv('DYNUAV_ROOT');
            if isempty(root)
                here = fileparts(mfilename('fullpath'));   % dynuav/platemo
                root = fileparts(fileparts(here));         % repository root
            end
            obj.instanceFile = fullfile(root,'problems_dynamic', ...
                terrDir{terrainID},sprintf('dyn_%s_%s_%s.mat', ...
                prefix{terrainID},sevName{severityID},freqName{frequencyID}));
            if ~exist(obj.instanceFile,'file')
                error('DYNUAV:instanceMissing', ...
                    ['Instance not found: %s\nRun buildSuite(''problems_dynamic'') ' ...
                     'from the dynamic-uav-benchmark repository first.'], ...
                    obj.instanceFile);
            end

            S = load(obj.instanceFile,'terrainStruct');
            obj.data = S.terrainStruct;
            if nCtrlOverride > 0
                if nCtrlOverride < 4
                    error('DYNUAV:nCtrl','nCtrl override must be at least 4.');
                end
                obj.data.n = nCtrlOverride;
            end
            if ~isfield(obj.data,'benchmark_version') || obj.data.benchmark_version < 2
                error('DYNUAV:staleSuite', ...
                    ['The generated suite is benchmark v1. Regenerate it with ' ...
                     'the v2 buildSuite before running PlatEMO experiments.']);
            end
            if ~isfield(obj.data,'endpoint_mode') || ...
                    ~strcmpi(char(obj.data.endpoint_mode),'terminal_vtol') || ...
                    ~isfield(obj.data,'terminal_zone_radius') || ...
                    ~isfield(obj.data,'terminal_climb_deg')
                error('DYNUAV:staleEndpoints', ...
                    ['This instance predates the low-altitude terminal-VTOL ' ...
                     'endpoint construction. Regenerate problems_dynamic with ' ...
                     'the current buildSuite before running experiments.']);
            end
            if ~isfield(obj.data,'G') || ~isfield(obj.data,'max_agl') || ...
                    ~isfield(obj.data,'ceiling_mode') || ...
                    ~strcmpi(char(obj.data.ceiling_mode),'terrain_relative_agl')
                error('DYNUAV:staleVerticalEnvelope', ...
                    ['This instance predates the terrain-relative AGL flight ' ...
                     'envelope. Regenerate problems_dynamic with the current buildSuite before running experiments.']);
            end
            if ~isfield(obj.data,'endpoint_inset') || ...
                    ~isfield(obj.data,'static_connected') || ...
                    ~logical(obj.data.static_connected) || ...
                    ~isfield(obj.data,'static_connectivity_rule')
                error('DYNUAV:staleStaticConnectivity', ...
                    ['This instance predates inset terminal pads and static ' ...
                     'mission-connectivity conditioning. Regenerate ' ...
                     'problems_dynamic with the current buildSuite.']);
            end

            if isfield(obj.data,'taut')
                obj.taut = obj.data.taut;
            else
                obj.taut = obj.data.tau_gen;
            end
            obj.envStates = obj.data.env_states;

            obj.M = 3;
            nInterior = obj.data.n - 2;

            % Decision vector:
            %   [z_depart, 7 interior en-route xyz controls, z_arrive]
            %
            % z_depart/z_arrive are the tops of explicit vertical terminal
            % legs at the fixed start/goal x-y positions. The en-route cubic
            % B-spline begins/ends at those terminal-top points. This models
            % VTOL departure/arrival explicitly instead of asking one smooth
            % B-spline to be both vertical at the endpoints and <=60 deg
            % immediately outside a small terminal circle.
            obj.D = 3*nInterior + 2;
            obj.encoding = ones(1,obj.D);

            xyzLo = [obj.data.xmin,obj.data.ymin,obj.data.zmin];
            xyzHi = [obj.data.xmax,obj.data.ymax,obj.data.zmax];
            obj.lower = [obj.data.start(3), ...
                         repmat(xyzLo,1,nInterior), ...
                         obj.data.end(3)];
            obj.upper = [obj.data.zmax, ...
                         repmat(xyzHi,1,nInterior), ...
                         obj.data.zmax];

            boxDiag = norm(xyzHi-xyzLo);
            obj.metricRef = [8*boxDiag,obj.data.zmax,2];

            % PlatEMO's constrained NDSort sums positive constraint values.
            % Our constraints have different physical units (metres/degrees),
            % so expose dimensionless relative violations to avoid arbitrary
            % unit-dependent selection pressure.
            obj.constraintScale = [max(obj.data.safeH,1), ...
                                   max(obj.data.max_agl,1), ...
                                   max(obj.data.d_safe,1), ...
                                   max(obj.data.min_turn_deg,1), ...
                                   max(obj.data.max_climb_deg,1)];
            obj.staticSeedAnchors = [];
        end

        function Population = Initialization(obj,N)
            % Seed from statically feasible terrain/building corridors only.
            %
            % Dynamic obstacles are deliberately NOT used here. Every dynamic
            % algorithm therefore starts from paths that already respect the
            % fixed world (terrain/buildings, ceiling, turn and climb limits)
            % but must still solve the actual time-varying obstacle problem.
            if nargin < 2, N = obj.N; end
            PopDec = obj.InitialDecisions(N);
            Population = obj.Evaluation(PopDec);
        end

        function PopDec = InitialDecisions(obj,N)
            %INITIALDECISIONS Return statically feasible seeds without evaluation.
            % Useful for diagnostic/feasibility wrappers that need the same
            % benchmark-neutral initializer without consuming duplicate FEs.
            if nargin < 2, N = obj.N; end
            PopDec = obj.StaticSeedDecisions(N);
        end

        function Population = Evaluation(obj,varargin)
            PopDec = obj.CalDec(varargin{1});
            [PopObj,PopCon] = obj.EvaluateBatch(PopDec,obj.FE);
            PopAdd = zeros(size(PopDec,1),1) + obj.FE;
            Population = SOLUTION(PopDec,PopObj,PopCon,PopAdd);
            obj.FE = obj.FE + length(Population);
        end

        function PopObj = CalObj(obj,PopDec)
            [PopObj,~] = obj.EvaluateBatch(obj.CalDec(PopDec),obj.FE);
        end

        function PopCon = CalCon(obj,PopDec)
            [~,PopCon] = obj.EvaluateBatch(obj.CalDec(PopDec),obj.FE);
        end

        function R = GetOptimum(obj,~)
            % No analytical PF is known. This row is a fixed normalization
            % reference used only by the custom dynamic-HV CalMetric method.
            R = obj.metricRef;
        end

        function R = GetPF(obj)
            R = [];
        end

        function score = CalMetric(obj,metName,Population)
            if isa(metName,'function_handle'), name = func2str(metName); else, name = char(metName); end
            if ~strcmpi(name,'HV')
                warning('DYNUAV:metric', ...
                    ['No analytical reference PF exists. Use HV for direct PlatEMO ' ...
                     'runs; IGD/MIGD requires an external pooled reference set.']);
                score = NaN;
                return;
            end

            adds = Population.adds(zeros(length(Population),1));
            states = floor(adds(:,1)./(obj.N*max(obj.taut,eps)));
            cuts = [0;find(states(1:end-1)~=states(2:end));length(states)];
            s = zeros(1,length(cuts)-1);
            for i = 1:length(s)
                sub = Population(cuts(i)+1:cuts(i+1));
                s(i) = HV(sub,obj.metricRef);
            end
            good = s(~isnan(s));
            if isempty(good), score = NaN; else, score = mean(good); end
        end

        function t = EnvironmentTime(obj,fe)
            % Optional fixed-time override is used only by characterization
            % and feasibility-witness tools; normal benchmark runs leave it [].
            if ~isempty(obj.fixedTime) && isfinite(obj.fixedTime)
                t = obj.fixedTime;
                if isfield(obj.data,'time_periodic') && logical(obj.data.time_periodic) && ...
                        isfield(obj.data,'T_horizon') && obj.data.T_horizon > 0
                    t = mod(t,obj.data.T_horizon);
                end
                return;
            end
            if ~isfinite(obj.taut) || obj.envStates <= 1
                t = 0;
                return;
            end
            state = floor(fe/(obj.N*obj.taut));
            k = mod(state,obj.envStates);
            t = k*(obj.data.T_horizon/obj.envStates);
        end

        function info = DiagnoseDecision(obj,dec,fe)
            %DIAGNOSEDECISION Detailed physical diagnostics for one decision.
            % This helper reports raw (un-normalized) constraint quantities
            % and localizes the steepest path segment. It is intended for
            % benchmark characterization and feasibility-witness analysis.
            if nargin < 3 || isempty(fe), fe = obj.FE; end
            dec = obj.CalDec(dec);
            if size(dec,1) ~= 1
                error('DYNUAV:diagnose','DiagnoseDecision expects one decision row.');
            end

            diagSamples = max(obj.staticConstraintSamples,obj.envelopeConstraintSamples);
            [path,ctrl,routePath,zDepart,zArrive] = ...
                obj.Decode(dec,diagSamples);
            seg = diff(routePath,1,1);
            horiz = hypot(seg(:,1),seg(:,2));
            climb = atan2d(abs(seg(:,3)),max(horiz,eps));
            [maxClimb,idx] = max(climb);

            segLen = sqrt(sum(seg.^2,2));
            routeCumLen = [0;cumsum(segLen)];
            routeTotalLen = routeCumLen(end);
            if routeTotalLen > 0
                frac0 = routeCumLen(idx)/routeTotalLen;
                frac1 = routeCumLen(idx+1)/routeTotalLen;
            else
                frac0 = 0; frac1 = 0;
            end

            fullSegLen = sqrt(sum(diff(path,1,1).^2,2));
            fullCumLen = [0;cumsum(fullSegLen)];
            fullTotalLen = fullCumLen(end);

            t0 = obj.EnvironmentTime(fe);
            times = pathTimes(path,obj.data.v_cruise,t0);

            obstacleTop = interp2(obj.data.X,obj.data.Y,obj.data.H, ...
                                  path(:,1),path(:,2),'linear');
            naturalGround = interp2(obj.data.X,obj.data.Y,obj.data.G, ...
                                    path(:,1),path(:,2),'linear');
            localCeiling = naturalGround + obj.data.max_agl;
            terrainMargin = obstacleTop + obj.data.safeH - path(:,3);
            [terrainViolation,terrainIdx] = max(terrainMargin);
            [ceilingViolation,ceilingIdx] = max(path(:,3) - localCeiling);

            % Weather is a soft operational hazard, not a solid
            % collision object. It remains in J3 risk, but C3 hard feasibility
            % applies only to traffic, intrusion, restrictions and closures.
            C = dynCodes();
            hardMask = obj.data.obs_class ~= C.class.weather;
            if any(hardMask)
                dHard = clearanceTrajectory(obj.data,path,times,hardMask);
                minClear = min(dHard(:,hardMask),[],2);
            else
                minClear = inf(size(path,1),1);
            end
            if all(isinf(minClear))
                obstacleViolation = -1;
            else
                obstacleViolation = max(-minClear);
            end

            turnViolation = obj.data.min_turn_deg - obj.MinInternalTurn(ctrl);
            climbViolation = obj.MaxClimbViolation(routePath,zDepart,zArrive);

            [sortedAngles,ord] = sort(climb,'descend');
            ntop = min(5,numel(ord));
            top = repmat(struct('segment',0,'angle_deg',0,'from',[0 0 0], ...
                'to',[0 0 0],'path_fraction',[0 0]),ntop,1);
            for q = 1:ntop
                k = ord(q);
                top(q).segment = k;
                top(q).angle_deg = sortedAngles(q);
                top(q).from = routePath(k,:);
                top(q).to = routePath(k+1,:);
                if routeTotalLen > 0
                    top(q).path_fraction = [routeCumLen(k),routeCumLen(k+1)]/routeTotalLen;
                end
            end

            info = struct();
            info.environment_time = t0;
            info.path = path;
            info.route_path = routePath;
            info.control_points = ctrl;
            info.z_depart = zDepart;
            info.z_arrive = zArrive;
            info.departure_leg_length = max(zDepart-obj.data.start(3),0);
            info.arrival_leg_length = max(zArrive-obj.data.end(3),0);
            info.terminal_climb_deg = obj.data.terminal_climb_deg;
            info.segment_climb_deg = climb;
            info.max_climb_deg = maxClimb;
            info.max_climb_segment = idx;
            info.max_climb_from = routePath(idx,:);
            info.max_climb_to = routePath(idx+1,:);
            info.max_climb_path_fraction = [frac0 frac1];
            info.max_climb_distance_from_start = routeCumLen(idx);
            info.max_climb_distance_to_end = routeTotalLen-routeCumLen(idx+1);
            info.raw_constraints = [terrainViolation,ceilingViolation, ...
                                    obstacleViolation,turnViolation,climbViolation];
            info.terrain_max_index = terrainIdx;
            info.terrain_max_point = path(terrainIdx,:);
            info.terrain_ground_height = naturalGround(terrainIdx);
            info.terrain_obstacle_top = obstacleTop(terrainIdx);
            info.terrain_required_height = obstacleTop(terrainIdx) + obj.data.safeH;
            info.ceiling_max_index = ceilingIdx;
            info.ceiling_max_point = path(ceilingIdx,:);
            info.ceiling_local_height = localCeiling(ceilingIdx);
            if fullTotalLen > 0
                info.terrain_path_fraction = fullCumLen(terrainIdx)/fullTotalLen;
            else
                info.terrain_path_fraction = 0;
            end
            info.top_climb_segments = top;
        end
    end

    methods(Access=private)
        function PopDec = StaticSeedDecisions(obj,N)
            % Find several low-altitude static corridors and perturb them.
            % This avoids wasting the dynamic adaptation window rediscovering
            % basic building/terrain feasibility from a wholly infeasible
            % random population.
            m = obj.data.n - 2;
            zr = obj.data.max_agl;

            % Static seed corridors are parameterised by clearance margin
            % above H+safeH, not by one global absolute altitude. This keeps
            % city seeds below the local AGL ceiling and lets mountain seeds
            % follow terrain/valleys instead of requiring a globally high
            % horizontal layer.
            margins = [0 5 10 20 30 45 60 80];
            margins = margins(margins <= obj.data.max_agl-obj.data.safeH-2);
            if isempty(margins), margins = 0; end

            inflations = [12 10 8 6 5 4 3 2 1 0];

            % Generate several static homotopies without consulting dynamic
            % obstacles. guideFrac bends the soft A* preference to either
            % side of the direct start-goal corridor and returns to zero at
            % both endpoints.
            guideFrac = [0 -0.18 0.18 -0.32 0.32 -0.45 0.45];

            anchors = zeros(0,obj.D);
            maxAnchors = 10;
            bestCV = inf;
            bestCon = nan(1,4);
            bestMargin = nan;
            bestInflate = nan;
            bestGuide = nan;
            nGridPaths = 0;
            nFittedDecisions = 0;
            nRoutes = 0;

            if ~isempty(obj.staticSeedAnchors)
                anchors = obj.staticSeedAnchors;
            else
                for iz = 1:numel(margins)
                    margin = margins(iz);
                    for ig = 1:numel(guideFrac)
                        found = false;
                        for ii = 1:numel(inflations)
                            xy = obj.StaticGridRoute(margin,inflations(ii),guideFrac(ig));
                            if isempty(xy), continue; end
                            nGridPaths = nGridPaths + 1;

                            dec = obj.RouteToDecision(xy,margin);
                            if isempty(dec), continue; end
                            nFittedDecisions = nFittedDecisions + 1;
                            nRoutes = nRoutes + 1;
                            con = obj.StaticConstraints(dec);
                            cv = sum(max(con,0));
                            if cv < bestCV
                                bestCV = cv;
                                bestCon = con;
                                bestMargin = margin;
                                bestInflate = inflations(ii);
                                bestGuide = guideFrac(ig);
                            end
                            if all(con <= 1e-8)
                                anchors(end+1,:) = dec; %#ok<AGROW>
                                found = true;
                                break;
                            end
                        end
                        if size(anchors,1) >= maxAnchors
                            break;
                        end
                        %#ok<NASGU> found
                    end
                    if size(anchors,1) >= maxAnchors
                        break;
                    end
                end
                obj.staticSeedAnchors = anchors;
            end

            if isempty(anchors)
                error('DYNUAV:staticSeed', ...
                    ['Could not construct a statically feasible seed path. ' ...
                     'Grid paths found=%d; fitted decisions=%d; evaluated=%d; ' ...
                     'best clearance margin=%.3f, inflation=%g, guide=%g, ' ...
                     'static constraints [terrain ceiling turn climb] = ' ...
                     '[%.6f %.6f %.6f %.6f], total positive CV=%.6f.'], ...
                    nGridPaths,nFittedDecisions,nRoutes,bestMargin,bestInflate,bestGuide, ...
                    bestCon(1),bestCon(2),bestCon(3),bestCon(4),bestCV);
            end

            % Diversify around the safe templates. Perturbations are screened
            % only against static constraints; current dynamic obstacle state
            % never enters the acceptance test.
            PopDec = zeros(N,obj.D);
            nMade = 0;
            scales = [1.0 0.6 0.35 0.18 0.08 0.03];
            xr = obj.data.xmax-obj.data.xmin;
            yr = obj.data.ymax-obj.data.ymin;
            xySigma0 = 0.012*max(xr,yr);
            zSigma0 = 0.004*zr;

            for is = 1:numel(scales)
                maxTry = max(200,20*N);
                for it = 1:maxTry
                    if nMade >= N, break; end
                    a = 1 + mod(nMade + it - 2,size(anchors,1));
                    baseDec = anchors(a,:);
                    zDepart = baseDec(1);
                    base = reshape(baseDec(2:1+3*m),3,m)';
                    zArrive = baseDec(end);
                    cand = base;

                    cand(:,1) = cand(:,1) + ...
                        scales(is)*xySigma0*randn(m,1);
                    cand(:,2) = cand(:,2) + ...
                        scales(is)*xySigma0*randn(m,1);
                    cand(:,3) = cand(:,3) + ...
                        scales(is)*zSigma0*randn(m,1);
                    zDepart = zDepart + scales(is)*zSigma0*randn;
                    zArrive = zArrive + scales(is)*zSigma0*randn;

                    cand(:,1) = min(max(cand(:,1),obj.data.xmin),obj.data.xmax);
                    cand(:,2) = min(max(cand(:,2),obj.data.ymin),obj.data.ymax);
                    cand(:,3) = min(max(cand(:,3),obj.data.zmin),obj.data.zmax);
                    zDepart = min(max(zDepart,obj.data.start(3)),obj.data.zmax);
                    zArrive = min(max(zArrive,obj.data.end(3)),obj.data.zmax);

                    dec = [zDepart,reshape(cand',1,[]),zArrive];
                    con = obj.StaticConstraints(dec);
                    if all(con <= 1e-8)
                        nMade = nMade + 1;
                        PopDec(nMade,:) = dec;
                    end
                end
                if nMade >= N, break; end
            end

            % A feasible duplicate is preferable to injecting a path that is
            % known to violate the static world. This fallback should be rare;
            % the smoke test reports diversity and static feasibility.
            while nMade < N
                a = 1 + mod(nMade,size(anchors,1));
                nMade = nMade + 1;
                PopDec(nMade,:) = anchors(a,:);
            end
        end

        function xy = StaticGridRoute(obj,margin,inflate,guideFrac)
            % Shortest 8-connected path through cells that admit a local
            % terrain-following altitude H+safeH+margin below G+max_agl.
            % Dynamic obstacles are intentionally absent.
            % guideFrac selects a soft, symmetric lateral route preference;
            % it creates different static homotopies without knowledge of
            % the current dynamic environment.
            if nargin < 4, guideFrac = 0; end
            % The A* search is deliberately only a 2-D corridor
            % generator. Do NOT try to infer climb reachability here from
            % straight-line distance to the endpoints: a detouring route can
            % accumulate substantially more horizontal distance and therefore
            % more legal climb. That earlier shortcut over-pruned the city
            % graph and produced no A* routes at all. Vertical feasibility is
            % assessed after a complete route is known and again on the dense
            % B-spline constraint grid.
            req = obj.data.H + obj.data.safeH + margin;
            localCeiling = obj.data.G + obj.data.max_agl;
            blocked = req > localCeiling + 1e-9;

            X = obj.data.X(:)';
            Y = obj.data.Y(:);
            [GX,GY] = meshgrid(X,Y);

            if inflate > 0
                ker = ones(2*inflate+1);
                blockedInfl = conv2(double(blocked),ker,'same') > 0;
            else
                blockedInfl = blocked;
            end
            free = ~blockedInfl;

            [~,sx] = min(abs(X-obj.data.start(1)));
            [~,sy] = min(abs(Y-obj.data.start(2)));
            [~,gx] = min(abs(X-obj.data.end(1)));
            [~,gy] = min(abs(Y-obj.data.end(2)));

            % Inflation is only a smoothing guard. Restore originally flyable
            % cells around the fixed endpoints so the route can enter/leave
            % them even when a nearby building was dilated into that region.
            rad = max(1,inflate);
            ys = max(1,sy-rad):min(size(free,1),sy+rad);
            xs = max(1,sx-rad):min(size(free,2),sx+rad);
            sub = ~blocked(ys,xs);
            free(ys,xs) = free(ys,xs) | sub;
            ys = max(1,gy-rad):min(size(free,1),gy+rad);
            xs = max(1,gx-rad):min(size(free,2),gx+rad);
            sub = ~blocked(ys,xs);
            free(ys,xs) = free(ys,xs) | sub;

            if blocked(sy,sx) || blocked(gy,gx)
                xy = [];
                return;
            end
            free(sy,sx) = true;
            free(gy,gx) = true;

            ny = size(free,1);
            nx = size(free,2);
            ids = reshape(1:ny*nx,ny,nx);
            s = []; t = []; w = [];

            % Four forward directions are enough for an undirected graph.
            dirs = [0 1;1 0;1 1;1 -1];
            hmin = min(req(:));
            hspan = max(max(req(:))-hmin,eps);
            penalty = 1 + 0.08*(req-hmin)/hspan;

            % Smooth lateral guide: zero offset at start/goal and maximum
            % offset near the middle of the mission. The term is deliberately
            % soft; static feasibility remains determined only by free cells.
            startXY = obj.data.start(1:2)';
            goalXY  = obj.data.end(1:2)';
            vv = goalXY-startXY;
            Lsg = max(norm(vv),eps);
            tt = ((GX-startXY(1))*vv(1) + (GY-startXY(2))*vv(2))/(Lsg^2);
            tt = min(max(tt,0),1);
            normal = [-vv(2),vv(1)]/Lsg;
            lat = (GX-startXY(1))*normal(1) + (GY-startXY(2))*normal(2);
            if abs(guideFrac) > eps
                targetLat = guideFrac*Lsg.*sin(pi*tt);
                guideScale = max(0.22*Lsg,1);
                penalty = penalty + 0.18*((lat-targetLat)/guideScale).^2;
            end

            for d = 1:size(dirs,1)
                dy = dirs(d,1); dx = dirs(d,2);
                y1 = max(1,1-dy):min(ny,ny-dy);
                x1 = max(1,1-dx):min(nx,nx-dx);
                y2 = y1 + dy;
                x2 = x1 + dx;

                A = ids(y1,x1);
                B = ids(y2,x2);
                F = free(y1,x1) & free(y2,x2);

                % A diagonal grid edge crosses the interior of one cell.
                % Require both orthogonal corner cells to be free as well;
                % otherwise the line can cut through a non-overflyable
                % building even though its two endpoint nodes are free.
                if dy ~= 0 && dx ~= 0
                    F = F & free(y1,x2) & free(y2,x1);
                end
                if ~any(F(:)), continue; end

                pa = penalty(y1,x1);
                pb = penalty(y2,x2);
                step = hypot(dx,dy);
                ww = step*0.5*(pa+pb);

                s = [s;A(F)]; %#ok<AGROW>
                t = [t;B(F)]; %#ok<AGROW>
                w = [w;ww(F)]; %#ok<AGROW>
            end

            if isempty(s)
                xy = [];
                return;
            end

            G = graph(s,t,w,ny*nx);
            sid = ids(sy,sx);
            gid = ids(gy,gx);
            p = shortestpath(G,sid,gid);
            if isempty(p)
                xy = [];
                return;
            end

            [py,px] = ind2sub([ny,nx],p(:));
            xv = X(px(:)); xv = xv(:);
            yv = Y(py(:)); yv = yv(:);
            xy = [xv,yv];
        end

        function dec = RouteToDecision(obj,xy,margin)
            % Fit the SAME clamped cubic B-spline used by Decode() to the
            % dense A* corridor. Simply taking five samples from the A* path
            % can make the smooth B-spline cut back through building corners;
            % least-squares fitting plus obstacle inflation greatly reduces
            % that mismatch.
            m = obj.data.n - 2;
            nCtrl = m + 2;
            ds = sqrt(sum(diff(xy,1,1).^2,2));
            s = [0;cumsum(ds)];
            L = s(end);
            if L <= eps
                dec = [];
                return;
            end

            nFit = min(160,max(50,size(xy,1)));
            sf = linspace(0,L,nFit)';
            u = sf/L;
            xdes = interp1(s,xy(:,1),sf,'linear');
            ydes = interp1(s,xy(:,2),sf,'linear');

            p = min(3,nCtrl-1);
            nInteriorKnots = nCtrl-p-1;
            if nInteriorKnots > 0
                interiorKnots = (1:nInteriorKnots)/(nInteriorKnots+1);
            else
                interiorKnots = [];
            end
            U = [zeros(1,p+1),interiorKnots,ones(1,p+1)];
            B = zeros(nFit,nCtrl);
            for r = 1:nFit-1
                for q = 1:nCtrl
                    B(r,q) = DYNUAV.BasisOne(q,p,u(r),U);
                end
            end
            B(end,end) = 1;

            % Fit x-y first, then construct the altitude target on the ACTUAL
            % fitted x-y spline. This matters in mountain terrain: following
            % H+safeH point-for-point can inherit very steep terrain slopes,
            % even though the UAV could climb earlier and use the available
            % AGL band to maintain its own <= max_climb_deg trajectory.
            fixedXY = B(:,1)*obj.data.start(1:2)' + ...
                      B(:,end)*obj.data.end(1:2)';
            rhsXY = [xdes,ydes] - fixedXY;
            PintXY = B(:,2:end-1) \ rhsXY;
            ctrlXY = [obj.data.start(1:2)';PintXY;obj.data.end(1:2)'];
            xyFit = B*ctrlXY;

            hfit = interp2(obj.data.X,obj.data.Y,obj.data.H, ...
                           xyFit(:,1),xyFit(:,2),'linear');
            gfit = interp2(obj.data.X,obj.data.Y,obj.data.G, ...
                           xyFit(:,1),xyFit(:,2),'linear');
            zfloor = hfit + obj.data.safeH + margin;
            zceil = gfit + obj.data.max_agl;
            if any(~isfinite(zfloor)) || any(~isfinite(zceil)) || ...
                    any(zfloor > zceil + 1e-8)
                dec = [];
                return;
            end

            dxy = hypot(diff(xyFit(:,1)),diff(xyFit(:,2)));
            sxy = [0;cumsum(dxy)];

            % Use a guarded climb angle when constructing the seed altitude
            % profile, leaving slack for the subsequent cubic B-spline fit.
            % If a conservative guard is impossible, progressively approach
            % the true benchmark limit. This changes initialization only; the
            % actual constraint remains max_climb_deg in StaticConstraints().
            guards = obj.data.max_climb_deg - [15 10 5 1];
            guards = unique(guards(guards > 1),'stable');
            zdes = [];
            for gg = guards
                [zcand,ok] = DYNUAV.BoundedSlopeProfile( ...
                    sxy,zfloor,zceil,gg);
                if ok
                    zdes = zcand;
                    break;
                end
            end
            if isempty(zdes)
                dec = [];
                return;
            end

            zDepart = max(zdes(1),obj.data.start(3));
            zArrive = max(zdes(end),obj.data.end(3));
            fixedZ = B(:,1)*zDepart + B(:,end)*zArrive;
            PintZ = B(:,2:end-1) \ (zdes-fixedZ);

            interior = [PintXY,PintZ];
            interior(:,1) = min(max(interior(:,1),obj.data.xmin),obj.data.xmax);
            interior(:,2) = min(max(interior(:,2),obj.data.ymin),obj.data.ymax);
            interior(:,3) = min(max(interior(:,3),obj.data.zmin),obj.data.zmax);

            zDepart = min(zDepart,obj.data.zmax);
            zArrive = min(zArrive,obj.data.zmax);
            dec = [zDepart,reshape(interior',1,[]),zArrive];
        end

        function con = StaticConstraints(obj,dec)
            [path,ctrl,routePath,zDepart,zArrive] = ...
                obj.Decode(dec,obj.envelopeConstraintSamples);
            obstacleTop = interp2(obj.data.X,obj.data.Y,obj.data.H, ...
                                  path(:,1),path(:,2),'linear');
            naturalGround = interp2(obj.data.X,obj.data.Y,obj.data.G, ...
                                    path(:,1),path(:,2),'linear');
            localCeiling = naturalGround + obj.data.max_agl;
            con = zeros(1,4);
            con(1) = max(obstacleTop + obj.data.safeH - path(:,3));
            con(2) = max(path(:,3) - localCeiling);
            con(3) = obj.data.min_turn_deg - obj.MinInternalTurn(ctrl);
            con(4) = obj.MaxClimbViolation(routePath,zDepart,zArrive);
        end

        function [PopObj,PopCon] = EvaluateBatch(obj,PopDec,fe)
            N = size(PopDec,1);
            PopObj = zeros(N,3);
            PopCon = zeros(N,5);
            t0 = obj.EnvironmentTime(fe);
            C = dynCodes();
            hardMask = obj.data.obs_class ~= C.class.weather;

            for i = 1:N
                [path,ctrl,~,~,~] = obj.Decode(PopDec(i,:),obj.pathSamples);

                seg = diff(path,1,1);
                PopObj(i,1) = sum(sqrt(sum(seg.^2,2)));
                PopObj(i,2) = mean(path(:,3));

                % Arrival times may extend beyond one physical scenario cycle.
                % Dynamic obstacle time wraps periodically, so a path crossing
                % T_horizon continues into the next cycle instead of seeing a
                % frozen terminal environment.
                times = pathTimes(path,obj.data.v_cruise,t0);
                PopObj(i,3) = pathRisk(obj.data,path,times,false);

                % C1/C2/C5 use the high-resolution static-envelope grid.
                % This is intentionally separate from C3: a 1001-point
                % mountain path was found to miss an 8.4 cm ceiling exceedance
                % that became visible at 10001 points.
                [envelopePath,ctrl,envelopeRoute,zDepart,zArrive] = ...
                    obj.Decode(PopDec(i,:),obj.envelopeConstraintSamples);
                obstacleTop = interp2(obj.data.X,obj.data.Y,obj.data.H, ...
                                      envelopePath(:,1),envelopePath(:,2),'linear');
                naturalGround = interp2(obj.data.X,obj.data.Y,obj.data.G, ...
                                        envelopePath(:,1),envelopePath(:,2),'linear');
                localCeiling = naturalGround + obj.data.max_agl;
                PopCon(i,1) = max(obstacleTop + obj.data.safeH - envelopePath(:,3));
                PopCon(i,2) = max(envelopePath(:,3) - localCeiling);

                % Hard dynamic collision stays on its own fixed dense grid.
                % clearanceTrajectory evaluates the same signed geometry as
                % point-wise clearanceEach, but vectorizes over all trajectory
                % samples for each obstacle. testClearanceTrajectory guards
                % numerical equivalence and feasibility-sign preservation.
                if obj.staticConstraintSamples == obj.envelopeConstraintSamples
                    dynamicPath = envelopePath;
                else
                    [dynamicPath,~,~,~,~] = ...
                        obj.Decode(PopDec(i,:),obj.staticConstraintSamples);
                end
                denseTimes = pathTimes(dynamicPath,obj.data.v_cruise,t0);
                if any(hardMask)
                    dHard = clearanceTrajectory(obj.data,dynamicPath,denseTimes,hardMask);
                    minClear = min(dHard(:,hardMask),[],2);
                else
                    minClear = inf(size(dynamicPath,1),1);
                end
                if all(isinf(minClear))
                    PopCon(i,3) = -1;
                else
                    PopCon(i,3) = max(-minClear);
                end

                PopCon(i,4) = obj.data.min_turn_deg - obj.MinInternalTurn(ctrl);
                PopCon(i,5) = obj.MaxClimbViolation(envelopeRoute,zDepart,zArrive);

                % Dimensionless relative violations. Signs are preserved, so
                % feasibility remains exactly PopCon <= 0.
                PopCon(i,:) = PopCon(i,:) ./ obj.constraintScale;
            end
        end

        function [path,ctrl,routePath,zDepart,zArrive] = Decode(obj,dec,nSamples)
            if nargin < 3 || isempty(nSamples), nSamples = obj.pathSamples; end
            m = obj.data.n-2;
            zDepart = dec(1);
            interior = reshape(dec(2:1+3*m),3,m)';
            zArrive = dec(end);

            % The route B-spline starts/ends at terminal-top points directly
            % above the fixed low-altitude mission endpoints.
            ctrl = [[obj.data.start(1:2)',zDepart]; ...
                    interior; ...
                    [obj.data.end(1:2)',zArrive]];
            routePath = DYNUAV.BSplineCurve(ctrl,nSamples);

            % Add the two explicit vertical VTOL legs and resample the complete
            % polyline approximately uniformly in 3-D arc length. This keeps
            % objectives, terrain checks, risk and arrival times aware of the
            % terminal motion rather than treating it as free teleportation.
            raw = [obj.data.start(:)';routePath;obj.data.end(:)'];
            ds = sqrt(sum(diff(raw,1,1).^2,2));
            s = [0;cumsum(ds)];
            keep = [true;diff(s) > 1e-12];
            raw = raw(keep,:);
            s = s(keep);
            if numel(s) < 2 || s(end) <= eps
                path = repmat(raw(1,:),nSamples,1);
            else
                sq = linspace(0,s(end),nSamples)';
                path = [interp1(s,raw(:,1),sq,'linear'), ...
                        interp1(s,raw(:,2),sq,'linear'), ...
                        interp1(s,raw(:,3),sq,'linear')];
                path(1,:) = obj.data.start(:)';
                path(end,:) = obj.data.end(:)';
            end
        end

        function a = MinInternalTurn(~,P)
            if size(P,1) < 3, a = 180; return; end
            vals = 180*ones(size(P,1)-2,1);
            for k = 2:size(P,1)-1
                vin = P(k-1,1:2)-P(k,1:2);
                vout = P(k+1,1:2)-P(k,1:2);
                den = norm(vin)*norm(vout);
                if den > eps
                    cc = max(-1,min(1,dot(vin,vout)/den));
                    vals(k-1) = acosd(cc);
                end
            end
            a = min(vals);
        end

        function v = MaxClimbViolation(obj,routePath,zDepart,zArrive)
            % Explicit terminal legs may be vertical; only the en-route
            % B-spline is subject to max_climb_deg. terminal_climb_deg applies
            % to the start/goal vertical legs themselves.
            d = diff(routePath,1,1);
            if isempty(d)
                routeViolation = -obj.data.max_climb_deg;
            else
                horiz = hypot(d(:,1),d(:,2));
                ang = atan2d(abs(d(:,3)),max(horiz,eps));
                routeViolation = max(ang-obj.data.max_climb_deg);
            end

            legViolation = -obj.data.terminal_climb_deg;
            if zDepart > obj.data.start(3) + 1e-12
                legViolation = max(legViolation,90-obj.data.terminal_climb_deg);
            end
            if zArrive > obj.data.end(3) + 1e-12
                legViolation = max(legViolation,90-obj.data.terminal_climb_deg);
            end
            v = max(routeViolation,legViolation);
        end
    end

    methods(Static,Access=private)
        function [z,ok] = BoundedSlopeProfile(s,lo,hi,maxAngleDeg)
            %BOUNDEDSLOPEPROFILE Lowest piecewise-linear altitude profile
            %inside [lo,hi] with |dz/ds| <= tan(maxAngleDeg).
            %
            % The forward pass propagates the interval of altitudes reachable
            % at each sample. The backward pass then selects the lowest
            % trajectory that can still connect to the chosen downstream
            % altitude. This is a small dependency-free feasibility solver
            % used only to construct static initialization seeds.
            s = s(:); lo = lo(:); hi = hi(:);
            n = numel(s);
            z = [];
            ok = false;
            if n == 0 || numel(lo) ~= n || numel(hi) ~= n || ...
                    any(~isfinite(s)) || any(~isfinite(lo)) || ...
                    any(~isfinite(hi)) || any(lo > hi + 1e-10)
                return;
            end
            if n == 1
                z = lo;
                ok = true;
                return;
            end

            ds = diff(s);
            if any(ds < -1e-12)
                return;
            end
            slope = tand(maxAngleDeg);
            L = zeros(n,1);
            Uv = zeros(n,1);
            L(1) = lo(1);
            Uv(1) = hi(1);
            if L(1) > Uv(1) + 1e-10, return; end

            for i = 2:n
                step = max(ds(i-1),0);
                L(i) = max(lo(i),L(i-1)-slope*step);
                Uv(i) = min(hi(i),Uv(i-1)+slope*step);
                if L(i) > Uv(i) + 1e-10
                    return;
                end
            end

            z = zeros(n,1);
            z(n) = L(n);
            for i = n-1:-1:1
                step = max(ds(i),0);
                zl = max(L(i),z(i+1)-slope*step);
                zu = min(Uv(i),z(i+1)+slope*step);
                if zl > zu + 1e-10
                    z = [];
                    return;
                end
                z(i) = zl;
            end
            ok = true;
        end

        function path = BSplineCurve(P,nSamples)
            % Cache basis matrices because the knot vector depends only on
            % the number of controls and requested sample count. Dense static
            % constraint checking would otherwise recompute thousands of
            % recursive basis evaluations for every function evaluation.
            n = size(P,1);
            persistent cacheKeys cacheBasis
            if isempty(cacheKeys)
                cacheKeys = {};
                cacheBasis = {};
            end
            key = sprintf('%d_%d',n,nSamples);
            hit = find(strcmp(cacheKeys,key),1);
            if isempty(hit)
                p = min(3,n-1);
                nInteriorKnots = n-p-1;
                if nInteriorKnots > 0
                    interior = (1:nInteriorKnots)/(nInteriorKnots+1);
                else
                    interior = [];
                end
                U = [zeros(1,p+1),interior,ones(1,p+1)];
                u = linspace(0,1,nSamples)';
                B = zeros(nSamples,n);
                for r = 1:nSamples-1
                    for ii = 1:n
                        B(r,ii) = DYNUAV.BasisOne(ii,p,u(r),U);
                    end
                end
                B(end,end) = 1;
                cacheKeys{end+1} = key;
                cacheBasis{end+1} = B;
            else
                B = cacheBasis{hit};
            end
            path = B*P;
        end

        function v = BasisOne(i,p,u,U)
            if p == 0
                v = double(U(i) <= u && u < U(i+1));
                return;
            end
            v = 0;
            den1 = U(i+p)-U(i);
            if den1 > 0
                v = v + (u-U(i))/den1 * DYNUAV.BasisOne(i,p-1,u,U);
            end
            den2 = U(i+p+1)-U(i+1);
            if den2 > 0
                v = v + (U(i+p+1)-u)/den2 * DYNUAV.BasisOne(i+1,p-1,u,U);
            end
        end
    end
end