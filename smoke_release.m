function smoke_release(platemoRoot)
% Dynamic-track package check: reference file, all 27 instances, one short
% scored run. Called by smoke_unified_release.
root=fileparts(mfilename('fullpath')); setupDYNUAVCEC(platemoRoot);
refFile=fullfile(root,'competition','reference','cec_reference_v1.mat');
assert(strcmp(cecFileSHA256(refFile),'6afe7fba59fe3939a0e30c8f1da9fb7d22a03fdf43eabc507b756b3cf50a7c98'));
W=whos('-file',refFile); assert(numel(W)==1&&strcmp(W.name,'pack'));
R=load(refFile,'pack'); keys={'schema','fronts','ideal','scale','hvReferencePoint','sourceReferenceSHA256','sourceNormalizationSHA256'};
assert(isequal(sort(fieldnames(R.pack)),sort(keys(:))));
assert(isequal(size(R.pack.fronts),[3 3 12]));
assert(sum(cellfun(@(x)size(x,1),R.pack.fronts),'all')==93050);
assert(all(cellfun(@(x)isnumeric(x)&&size(x,2)==3&&all(isfinite(x),'all'),R.pack.fronts),'all'));
rng(20261205,'twister');
fields={};
for t=1:3
 for s=1:3
  for f=1:3
   P=DYNUAVCEC('N',2,'maxFE',2,'parameter',{t,s,f,101,0});
   assert(startsWith(P.instanceFile,fullfile(root,'problems_dynamic')));
   W=whos('-file',P.instanceFile);
   assert(numel(W)==1&&strcmp(W.name,'terrainStruct'));
   J=jsondecode(fileread(strrep(P.instanceFile,'.mat','.json')));
   matFields=fieldnames(P.data);
   expected=union(setdiff(fieldnames(J),{'G_size','H_size','note'}),{'G','H','X','Y'});
   assert(isequal(sort(matFields),sort(expected)),'MAT/JSON field inventory mismatch.');
   fields=union(fields,matFields);
   A=P.Initialization(2);
   assert(P.FE==2&&P.D==23&&P.M==3&&all(isfinite([A.objs,A.cons]),'all'));
  end
 end
end
% Short end-to-end scoring check with a declared stop.
P=CECRecordedProblem(12,12,96,'N',2,'maxFE',23040,'parameter',{2,2,3,101,0});
A=P.Initialization(2); P.Report(unique(A.decs,'rows','stable')); P.DeclareStop();
S=P.FinalizeReports(); S.algorithm='SMOKE'; S.terrainID=2; S.severityID=2; S.frequencyID=3; S.seed=20261205;
[Q,T]=cecScore(S,refFile); assert(Q.meanQuality==0&&height(T)==60&&Q.offlineScoringFE==0);
fprintf('PASS: 27 dynamic instances; 56 counted FEs; reference file verified.\n');

end
