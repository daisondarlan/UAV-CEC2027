classdef UAVDynamic < DYNUAV
% <2027> <multi> <real> <constrained> <dynamic>
% UAV path planning, Track B (dynamic, DYNUAV) of the proposed IEEE CEC 2027 competition
% terrain   --- 1 --- 1 city, 2 suburban, 3 mountain
% severity  --- 2 --- 1 low, 2 medium, 3 high
% frequency --- 2 --- 1 slow, 2 medium, 3 fast
%
% This class makes the 27 dynamic instances selectable in the PlatEMO GUI,
% so that they can be explored with PlatEMO's own algorithms, including its
% dynamic ones (for example DNSGAII). It uses the problem definition DYNUAV
% unchanged and follows PlatEMO's convention for dynamic problems: the
% environment changes every taut generations (taut = 50, 25 or 10 for slow,
% medium or fast changes), so a state lasts N*taut evaluations. One full
% 120-second cycle of 12 states therefore needs 12*N*taut evaluations.
%
% Official runs differ: cecRun changes the state after a fixed number of
% evaluations B, independent of N, and scores 60 checkpoints. GUI results
% are therefore not competition scores; use cecRun and cecScore for those.
%
% Run setupUAVCEC('/path/to/PlatEMO') before platemo() in each session.
end
