function [calMag,resumoMag] = calibrarMagnetometro(dadosMag)
% Usar dadosMag = adquirirIMU(60) ou readtable de um CSV de rotacoes 3D.
% Os tres canais ja foram alinhados em adquirirIMU. Unidades: contagens.
M = [dadosMag.Mx_al dadosMag.My_al dadosMag.Mz_al];
ok = bitand(dadosMag.estado,14)==0 & all(isfinite(M),2);
M = M(ok,:);
fprintf('Magnetometro: %d validas em %d linhas.\n',size(M,1),height(dadosMag));
assert(size(M,1)>=2,'Sem leituras magneticas suficientes.');
% O ponto medio de cada par de extremos estima o desvio aditivo.
minimo = min(M,[],1);
maximo = max(M,[],1);
offset = (maximo+minimo)/2;
raio = (maximo-minimo)/2;
assert(all(raio>0),'Um dos eixos nao varia. Verifica a leitura.');
% Ajustar as tres semi-amplitudes ao mesmo raio medio.
escala = mean(raio)./raio;
Mc = (M-offset).*escala;
resumoMag = table(minimo',maximo',offset',raio',escala',...
    'VariableNames',{'Minimo','Maximo','Offset','Raio','Fator'},...
    'RowNames',{'X','Y','Z'});
disp(resumoMag)
% Diagnosticos de cobertura. Os octantes por si so nao garantem cobertura.
octante = 1 + (Mc>=0)*[1;2;4];
contagem = accumarray(octante,1,[8 1]);
fprintf('Octantes ocupados: %d/8 | contagens:',nnz(contagem));
fprintf(' %d',contagem); fprintf('\n');
if any(contagem==0) || rank(Mc-mean(Mc,1))<3
    warning('Cobertura 3D limitada. Rever os graficos antes de usar os parametros.');
end
normas = [vecnorm(M-offset,2,2) vecnorm(Mc,2,2)];
cv = 100*std(normas,0,1)./mean(normas,1);
fprintf('CV da norma (%%): centrada %.2f | centrada e escalada %.2f\n',cv);
calMag = struct('offset',offset,'escala',escala,'octantes',contagem,'cv_pct',cv);
% Os dois graficos usam a mesma escala e orientacao.
figure('Name','Magnetometro - calibracao preliminar','Color','w');
tiledlayout(1,2);
lim = 1.05*max(abs([M;Mc]),[],'all');
for j=1:2
    if j==1, Z=M; titulo='Alinhado'; else, Z=Mc; titulo='Corrigido'; end
    nexttile
    scatter3(Z(:,1),Z(:,2),Z(:,3),6,find(ok),'filled');
    hold on; plot3(0,0,0,'k+','MarkerSize',10,'LineWidth',2);
    axis equal; axis(lim*[-1 1 -1 1 -1 1]); grid on; view(35,25)
    xlabel('X'); ylabel('Y'); zlabel('Z'); title(titulo)
end
sgtitle('Campo em contagens | cor por ordem de aquisicao');
figure('Name','Magnetometro - projecoes','Color','w');
tiledlayout(1,3);
pares = [1 2; 1 3; 2 3]; nomes = 'XYZ';
for j=1:3
    x=pares(j,1); y=pares(j,2);
    nexttile
    plot(M(:,x),M(:,y),'.',Mc(:,x),Mc(:,y),'.'); grid on; axis equal
    xlabel(nomes(x)); ylabel(nomes(y));
    if j==1, legend('Alinhado','Corrigido','Location','best'); end
end
end
