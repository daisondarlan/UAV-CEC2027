function R=staticCECLoadReference(file,expectedHash,id)
% Trusted organizer selects and pins expected hash, not supplied by entrant.
assert(isscalar(id)&&ismember(id,1:14));
assert(ischar(expectedHash)&&~isempty(regexp(expectedHash,'^[a-f0-9]{64}$','once')));
assert(strcmp(staticCECFileSHA256(file),expectedHash),'StaticCEC:ReferenceHash','Wrong reference hash.');
B=load(file,'schema','references');
assert(strcmp(B.schema,'STATICUAV_CEC_REFERENCE_V1')&&numel(B.references)==14);
R=B.references{id}; assert(R.instanceID==id);
end
