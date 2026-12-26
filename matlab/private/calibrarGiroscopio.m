function [bias, resultado, resumo] = calibrarGiroscopio(cal, val)
% Em repouso: [bias,resultado,resumo] = calibrarGiroscopio(dados_calibracao,dados_validacao)
% Sem argumentos, le os dois CSV do ensaio de 24/12/2026 em matlab/dados.
% Colunas dos vetores: X, Y, Z. Bias em graus/s e integrais em graus.
if nargin == 0
    pasta = fullfile(fileparts(fileparts(mfilename('fullpath'))),'dados');
    cal = readtable(fullfile(pasta,'imu_20261224_113845_963.csv'));
    val = readtable(fullfile(pasta,'imu_20261224_114030_368.csv'));
elseif nargin ~= 2
    error('Indica as duas tabelas ou executa sem argumentos.');
end
if isequaln(cal,val)
    error('A validacao deve usar uma segunda aquisicao.');
end

% Verificar tempos, indices e erros do MPU antes da integracao.
[tc,Gc] = extrair(cal);
[t,Gv] = extrair(val);
% Cada coluna corresponde a um eixo. Usar apenas o primeiro ensaio.
bias = mean(Gc,1);
% Subtrair o mesmo vetor a todas as amostras do segundo ensaio.
Gcorr = Gv - bias;
% Integrar com os tempos reais, iniciando os tres angulos em zero.
antes = cumtrapz(t,Gv,1);
depois = cumtrapz(t,Gcorr,1);

resumo = table(bias.',mean(Gv,1).',mean(Gcorr,1).',std(Gv,0,1).',...
    antes(end,:).',depois(end,:).',max(abs(depois),[],1).',...
    'VariableNames',{'Bias_dps','MediaVal_dps','Residual_dps','StdVal_dps',...
    'FinalAntes_deg','FinalDepois_deg','PicoAbsDepois_deg'},'RowNames',{'X','Y','Z'});
disp(resumo)
resultado = struct('t_s',t,'G_dps',Gv,'Gcorr_dps',Gcorr,...
    'antes_deg',antes,'depois_deg',depois,'bias_dps',bias);
% Janela exploratoria para os dois ensaios de 30 s. Nenhum ponto e
% retirado do calculo do bias nem da validacao acima.
if min(tc(end),t(end)) >= 20
    fprintf('Desvio padrao de Gy [5,20[ s: calibracao %.4f, validacao %.4f graus/s\n',...
        std(Gc(tc>=5 & tc<20,2)),std(Gv(t>=5 & t<20,2)));
end
figure('Color','w','Name','Validacao do giroscopio');
tiledlayout(2,1,'TileSpacing','compact');
nexttile; plot(t,antes); grid on; ylabel('Angulo (graus)');
title('Antes da correcao'); legend('X','Y','Z','Location','eastoutside');
nexttile; plot(t,depois); grid on; ylabel('Angulo (graus)');
title('Depois da correcao (escala ampliada)'); xlabel('Tempo (s)');
legend('X','Y','Z','Location','eastoutside');
end

function [t,G] = extrair(d)
t = d.t_us/1e6;
G = [d.Gx_dps d.Gy_dps d.Gz_dps];
if numel(t)<2 || any(~isfinite(t)) || any(diff(t)<=0) || ...
        any(diff(d.k)~=1) || any(diff(d.t_us)~=d.dt_us(2:end)) || ...
        any(~isfinite(G(:))) || any(bitand(d.estado,1)~=0)
    error('Verifica os tempos, as lacunas e as falhas do giroscopio.');
end
end
