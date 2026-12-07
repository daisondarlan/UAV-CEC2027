function C = dynCodes()
%DYNCODES Numeric code tables for the dynamic UAV benchmark obstacle model.
%
%   Every obstacle is a point in the product space
%       shape x centre-motion x extent-law x lifecycle
%   plus parameters. Codes are stored as numbers (never strings, never struct
%   arrays) so the .mat file loads as flat ndarrays in Python.
%
%   These tables MUST stay in sync with python/dynuav.py.

% v2 headline instances use only column/sphere/slab. prism and tube retain
% their historical numeric codes as reserved experimental shapes so old files
% remain readable; validate_instance rejects them in headline v2 data.
C.shape  = struct('column',1, 'sphere',2, 'prism',3, 'slab',4, 'tube',5);
C.motion = struct('fixed',1, 'linear',2, 'waypoint',3, 'orbit',4);
C.extent = struct('const',1, 'breathe',2, 'grow',3, 'pulse',4);
C.life   = struct('always',1, 'onset',2, 'window',3, 'intermittent',4);
C.bound  = struct('reflect',1, 'wrap',2, 'expire',3);
C.class  = struct('traffic',1, 'intrusion',2, 'restriction',3, ...
                  'weather',4, 'closure',5);
end
