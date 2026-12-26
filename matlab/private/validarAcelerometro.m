function [resumo, offset, escala] = validarAcelerometro(faces, ficheiros)
% Sem argumentos: usa as seis faces e tres registos anteriores.
% Para um novo ensaio: validarAcelerometro("faces_....csv",["imu_....csv","imu_....csv"])
% Indicar os nomes dos ficheiros na subpasta dados.
pasta = fullfile(fileparts(fileparts(mfilename('fullpath'))),'dados');
if nargin<1
    faces = "faces_20261224_120619_713.csv";
end
if nargin<2
    ficheiros = ["imu_20261224_112641_448.csv";"imu_20261224_113845_963.csv"; ...
                 "imu_20261224_114030_368.csv"];
end
[offset,escala]=lerSeisFaces(faces);
ficheiros = string(ficheiros(:));
n = numel(ficheiros);
antes = zeros(n,1); depois = zeros(n,1); N = zeros(n,1);
for i=1:n
    d = readtable(fullfile(pasta,ficheiros(i)));
    A = [d.Ax_g d.Ay_g d.Az_g];
    assert(~isempty(A) && all(isfinite(A(:))) && all(bitand(d.estado,1)==0), ...
        'Leituras do acelerometro em falta em %s.',ficheiros(i));
    Ac = (A-offset)./escala;
    % Norma de cada amostra em g. Multiplicar por 1000 para obter mg.
    antes(i) = 1000*sqrt(mean((vecnorm(A,2,2)-1).^2));
    depois(i) = 1000*sqrt(mean((vecnorm(Ac,2,2)-1).^2));
    N(i) = height(d);
end
resumo = table(ficheiros,N,antes,depois,'VariableNames',...
    {'Registo','N','RMSE_antes_mg','RMSE_depois_mg'});
disp(resumo)
figure('Name','Acelerometro em repouso','Color','w');
bar([antes depois]); grid on; ylabel('RMSE da norma (mg)');
xticks(1:n); xlabel('Registo (ordem da tabela)');
legend('Antes','Depois','Location','best');
end
