function [r,resumo] = testeYaw(modo,porta,modelo)
% testeYaw() ou testeYaw("esp32","",modelo)
if nargin<1, modo="dados"; end
if nargin<2, porta=""; end
pasta=fullfile(fileparts(mfilename('fullpath')),'dados');
if nargin<3
    disp('A usar a calibração XY guardada no projeto.');
    s=load(fullfile(pasta,'rumoXY_20261225_132929_086.mat'),'modelo');
    modelo=s.modelo;
end
%% 1. Teste inicial. Comparar o giro com os dois filtros de ganho conjunto.
d=registoEnsaio(modo,porta,"20261225_131154_379",40, ...
    "Repouso 3 s. Direita, centro, esquerda, centro. Mantém os últimos 5 s.");
[r,~]=kalmanYaw(d,modelo,3);
%% 2. Problema. Uma referência magnética perturbada pode alterar o desvio.
% Em repouso o Gz médio deve aproximar-se do desvio estimado.
if string(modo)=="dados"
    d120=readtable(fullfile(pasta,'imu_20261225_140639_977.csv'));
    diagnosticarYaw120(d120);
end
%% 3. Solução. Estimar o desvio em repouso e corrigir apenas o rumo pelo campo.
% Usa-se a média das velocidades nos extremos de cada intervalo.
z=estimarZARU(d,40);
if ~isfield(modelo,'tolerancia')
    original=load(fullfile(pasta,'rumoXY_20261225_132929_086.mat'),'modelo','registos');
    assert(norm(modelo.B-original.modelo.B)<1e-6 && norm(modelo.centro-original.modelo.centro)<1e-6, ...
        'Para outra calibração, fornecer modelo.tolerancia.');
    modelo.tolerancia=toleranciaXY(modelo,original.registos);
end
[seguro,~,aceita,~,~,~,usar,inicial]=corrigirRumo(d,z,modelo,modelo.tolerancia);
t=z.t; fixo=z.fixo; zaru=z.zaru;
r.zaru=zaru; r.atualiza=z.atualiza; r.biasZARU=z.bias;
%% 4. Validação. Últimos cinco segundos, sem impor que o ângulo seja zero.
r.final=seguro; r.aceitaFinal=aceita & usar;
Y=[fixo zaru seguro]; medias=mean(Y(t>=35,:),1);
resumo=table(inicial,usar,nnz(r.aceitaFinal),medias(1),medias(2),medias(3), ...
    'VariableNames',{'NormaInicial','UsarMag','Aceites','Fixo','ZARU','Final'});
disp(resumo)
figure('Name','Comparação do rumo relativo');
plot(t,[fixo zaru seguro]); grid on; xlabel('Tempo (s)'); ylabel('Yaw (graus)');
legend('Desvio fixo','ZARU','ZARU e seleção do campo');
if string(modo)=="dados"
    % Comparação original de 40 e 120 s, incluindo a tolerância sem arredondar.
    [referencia,~]=validarCampoYaw();
    if nargin<3
        assert(abs(resumo.Final-referencia.ComArranque(1))<1e-6);
    end
end
end
