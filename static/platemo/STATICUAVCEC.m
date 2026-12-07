classdef STATICUAVCEC < PROBLEM
% <multi> <real> <constrained>
% Track A (static) of the IEEE CEC 2027 UAV competition: a deterministic
% variant of the published static benchmark (no stochastic repair).
% instance --- 1 --- Instance ID (1..14)
% Explicit XYZ cubic spline, fixed elevated terminals, 2 objectives, 5 constraints.
    properties(SetAccess=private)
        instanceID
        instanceFile
        data
        startPoint
        goalPoint
        clearance = 5
        ceiling
        nfzCenter
        nfzRadius
        headingLimit = 45
        climbLimit = 60
        objectiveSamples = 201
        constraintSamples = 10001
        constraintScale
        terrainGradient
    end
    methods
        function Setting(obj)
            [id,nCtrlOverride]=obj.ParameterSet(1,0);
            assert(isequal(nCtrlOverride,0),'STATICUAV:Controls','Competition control counts are fixed.');
            assert(isscalar(id)&&isfinite(id)&&id==floor(id)&&id>=1&&id<=14,'STATICUAV:Instance','Invalid instance ID.');
            names={'terrainStruct_c_100.mat','terrainStruct_c_100_20_nofly.mat','terrainStruct_c_150.mat','terrainStruct_c_70_40_nofly.mat', ...
                'terrainStruct_m_100.mat','terrainStruct_m_100_30c_nofly.mat','terrainStruct_m_100_30nc_nofly.mat','terrainStruct_m_200.mat', ...
                'terrainStruct_m_200_20c_nofly.mat','terrainStruct_m_200_25nc_nofly.mat','terrainStruct_s_110_20_nofly.mat', ...
                'terrainStruct_s_120.mat','terrainStruct_s_180.mat','terrainStruct_s_80_40_nofly.mat'};
            root=fileparts(fileparts(mfilename('fullpath')));
            obj.instanceID=id;
            obj.instanceFile=fullfile(root,'upstream','problems',names{id});
            L=load(obj.instanceFile,'terrainStruct'); obj.data=L.terrainStruct;
            % Maps 1 and 3 (city, no NFZ) use eleven control points; the
            % field n stored in their MAT files (7) is overridden here.
            if ismember(id,[1,3]), obj.data.n=11; end
            M=obj.data; obj.ceiling=M.zmax;
            assert(isequal(size(M.H),[200,200])&&all(isfinite(M.H),'all'));
            obj.terrainGradient=[max(abs(diff(double(M.H),1,2)),[],'all'),max(abs(diff(double(M.H),1,1)),[],'all')];
            % Fixed en-route terminals. Keep original XY and any original
            % altitude above H+clearance+1; otherwise raise to that level.
            % The extra metre is a provisional deterministic endpoint margin,
            % not a claim about actual takeoff/landing.
            obj.startPoint=reshape(M.start,1,3); obj.goalPoint=reshape(M.end,1,3);
            obj.startPoint(3)=max(obj.startPoint(3),M.H(M.start(2),M.start(1))+obj.clearance+1);
            obj.goalPoint(3)=max(obj.goalPoint(3),M.H(M.end(2),M.end(1))+obj.clearance+1);
            assert(max([obj.startPoint(3),obj.goalPoint(3)])<=obj.ceiling);
            obj.nfzCenter=[]; obj.nfzRadius=0;
            if isfield(M,'nofly_c')
                obj.nfzCenter=reshape(M.nofly_c,1,2); obj.nfzRadius=M.nofly_r;
            elseif id==14
                % Map 14 has no NFZ fields; its NFZ is the published 40 m mask.
                obj.nfzCenter=[100,100]; obj.nfzRadius=40;
            end
            obj.M=2; obj.D=3*(M.n-2); obj.encoding=ones(1,obj.D);
            obj.lower=repmat([M.xmin,M.ymin,M.zmin],1,M.n-2);
            obj.upper=repmat([M.xmax,M.ymax,obj.ceiling],1,M.n-2);
            obj.constraintScale=[obj.clearance,max(obj.ceiling,1),max(obj.nfzRadius,1),obj.headingLimit,obj.climbLimit];
        end
        function Population=Evaluation(obj,varargin)
            X=varargin{1};
            assert(isnumeric(X)&&isreal(X)&&size(X,2)==obj.D&&all(isfinite(X),'all'),'STATICUAV:Decisions','Invalid decision matrix.');
            assert(obj.FE+size(X,1)<=obj.maxFE,'STATICUAV:Budget','Evaluation exceeds budget.');
            X=obj.CalDec(X);
            [F,C]=obj.EvaluateBatch(X,obj.constraintSamples);
            Population=SOLUTION(X,F,C,varargin{2:end});
            obj.FE=obj.FE+length(Population);
        end
        function F=CalObj(obj,X)
            % Development interface; counted-only competition runner later.
            [F,~]=obj.EvaluateBatch(obj.CalDec(X),obj.constraintSamples);
        end
        function C=CalCon(obj,X)
            [~,C]=obj.EvaluateBatch(obj.CalDec(X),obj.constraintSamples);
        end
        function R=GetOptimum(obj,~)
            % No analytical PF. Loose bound for development only, not official score.
            R=[(obj.data.n-1)*norm([obj.data.xmax-obj.data.xmin,obj.data.ymax-obj.data.ymin,obj.ceiling-obj.data.zmin]),obj.ceiling+1];
        end
        function R=GetPF(~)
            R=[];
        end
        function [path,ctrl]=Decode(obj,x,nSamples)
            assert(isrow(x)&&numel(x)==obj.D&&all(isfinite(x)));
            ctrl=[obj.startPoint;reshape(x,3,[])';obj.goalPoint];
            path=staticUAVBasis(size(ctrl,1),nSamples)*ctrl;
            % suppress floating boundary overshoots only (convex hull property)
            path(:,1)=min(obj.data.xmax,max(obj.data.xmin,path(:,1)));
            path(:,2)=min(obj.data.ymax,max(obj.data.ymin,path(:,2)));
            path(1,:)=obj.startPoint; path(end,:)=obj.goalPoint;
        end
        function [F,C,raw]=EvaluateBatch(obj,X,nSamples)
            % Research diagnostic access; not permitted as an oracle in official search.
            assert(isnumeric(X)&&isreal(X)&&size(X,2)==obj.D&&all(isfinite(X),'all'));
            assert(all(X>=obj.lower & X<=obj.upper,'all'));
            F=zeros(size(X,1),2); raw=zeros(size(X,1),5);
            for i=1:size(X,1)
                [P,ctrl]=obj.Decode(X(i,:),nSamples);
                Q=obj.Decode(X(i,:),obj.objectiveSamples);
                F(i,:)=[sum(vecnorm(diff(Q),2,2)),mean(Q(:,3))];
                [raw(i,1),~,~,errXYZ]=staticUAVClearanceBound(P,ctrl,double(obj.data.H),obj.clearance,obj.terrainGradient);
                % Convex-hull property certifies the absolute ceiling.
                raw(i,2)=max(ctrl(:,3))-obj.ceiling;
                if isempty(obj.nfzCenter)
                    raw(i,3)=-1;
                else
                    % Exact minimum distance of NFZ center to each sampled
                    % XY chord; not just checking the sample endpoints.
                    a=P(1:end-1,1:2)-obj.nfzCenter; v=diff(P(:,1:2));
                    vv=sum(v.^2,2); t=zeros(size(vv)); nz=vv>0;
                    t(nz)=min(1,max(0,-sum(a(nz,:).*v(nz,:),2)./vv(nz)));
                    raw(i,3)=obj.nfzRadius-min(vecnorm(a+t.*v,2,2))+norm(errXYZ(1:2))+1e-9;
                end
                % Explicit control-polygon heading constraint. Unlike tiny
                % adjacent dense-sample turns this gives nontrivial heading limits.
                v=diff(ctrl(:,1:2)); n=vecnorm(v,2,2);
                if any(n<=1e-10)
                    raw(i,4)=180-obj.headingLimit;
                else
                    d=sum(v(1:end-1,:).*v(2:end,:),2)./(n(1:end-1).*n(2:end));
                    raw(i,4)=max(acosd(min(1,max(-1,d))))-obj.headingLimit;
                end
                subdivisions=128;
                if nSamples>obj.constraintSamples, subdivisions=512; end
                raw(i,5)=staticUAVClimbBound(ctrl,subdivisions)-obj.climbLimit;
            end
            C=raw./obj.constraintScale;
            assert(all(isfinite([F,C]),'all'));
        end
    end
end
