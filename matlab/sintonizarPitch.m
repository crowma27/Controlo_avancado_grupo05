function [tabelaR,tabelaQ] = sintonizarPitch()
% Repetir o ensaio de pitch com os CSV originais. Nao requer hardware.
pasta = fullfile(fileparts(mfilename('fullpath')),'dados');
d = readtable(fullfile(pasta,'imu_20261224_125133_414.csv'));
[offset,escala]=lerSeisFaces();
fatores = [0.01;0.1;1;10;100];
% Alterar so uma covariancia por ensaio, com P inicial fixo.
tabelaR = comparar('R',d,offset,escala,fatores,ones(5,1));
tabelaQ = comparar('Q',d,offset,escala,ones(5,1),fatores);
assert(isequal(tabelaR{3,2:end},tabelaQ{3,2:end}),'As referencias diferem.');
end

function resumo = comparar(nome,d,offset,escala,fr,fq)
valores = zeros(5,4); curvas = zeros(height(d),5);
fig = figure('Name',['Sensibilidade a ' nome],'Color','w');
layout = tiledlayout(fig,2,1);
az = nexttile(layout); hold(az,'on');
ab = nexttile(layout); hold(ab,'on');
for j = 1:5
    % false evita abrir uma figura por execucao do filtro.
    r = kalmanPitch(d,offset,escala,fr(j),0.01,fq(j),false);
    patamar = r.t>=6 & r.t<11;
    fim = r.t>r.t(end)-1;
    valores(j,:) = [r.ganho(end),std(r.pitch(patamar)),mean(r.pitch(fim)),r.bias(end)];
    curvas(:,j) = r.pitch;
    plot(ab,r.t,r.bias,'LineWidth',1.2);
end
fator = fr.*fq; % uma das colunas vale sempre 1
resumo = array2table([fator valores],'VariableNames',...
    {'Fator','GanhoFinal','StdPatamar_deg','Regresso_deg','BiasFinal_dps'});
fprintf('\nVariacao de %s\n',nome); disp(resumo)
plot(az,r.t,curvas-curvas(:,3),'LineWidth',1.2);
xlim(az,[4.5 5.75]); grid(az,'on');
title(az,'Fim da primeira rotacao'); ylabel(az,'Diferenca para referencia (graus)'); xlabel(az,'Tempo (s)');
legend(az,string(fator) + " x " + string(nome),'Location','bestoutside');
xlim(ab,[2 15]); grid(ab,'on'); ylabel(ab,'Bias Y (graus/s)'); xlabel(ab,'Tempo (s)');
end
