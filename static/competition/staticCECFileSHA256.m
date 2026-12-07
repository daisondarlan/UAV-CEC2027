function h=staticCECFileSHA256(path)
% Organizer Linux environment; safely quote path, reject unusual shell chars.
path=char(path);
assert(isfile(path)&&~any(path==char(39))&&~any(path==newline),'CEC:HashPath','Invalid hash path.');
[rc,out]=system(['sha256sum -- ''' path '''']);
assert(rc==0,'CEC:HashFailed','SHA256 failed for %s',path);
h=regexp(out,'^[a-fA-F0-9]{64}','match','once');
assert(~isempty(h),'CEC:HashFailed','Invalid SHA256 output.');
h=lower(h);
end
