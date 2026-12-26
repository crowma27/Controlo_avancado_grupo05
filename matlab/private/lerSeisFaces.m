function [offset,escala]=lerSeisFaces(nome)
% A semissoma corrige o zero. A semidiferença corrige a escala.
if nargin==0, nome="faces_20261224_120619_713.csv"; end
pasta=fullfile(fileparts(fileparts(mfilename('fullpath'))),'dados');
f = readtable(fullfile(pasta,nome),'TextType','string');
% Calibracao das seis faces, sem depender de variaveis do Workspace.
[ok,idx] = ismember(["+X";"-X";"+Y";"-Y";"+Z";"-Z"],string(f.Face));
assert(all(ok) && height(f)==6,'Verificar as seis faces.');
a = f{idx,{'Ax_g','Ay_g','Az_g'}};
pos = [a(1,1) a(3,2) a(5,3)];
neg = [a(2,1) a(4,2) a(6,3)];
offset = (pos+neg)/2;
escala = (pos-neg)/2;
assert(all(escala>0),'Escala invalida.');
end
