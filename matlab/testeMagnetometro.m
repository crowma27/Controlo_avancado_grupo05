function [resumo,modelo,comparacao] = testeMagnetometro(modo,porta)
% testeMagnetometro() ou testeMagnetometro("esp32")
if nargin<1, modo="dados"; end
if nargin<2, porta=""; end
%% 1. Teste inicial. Comparar a cobertura de duas rotações tridimensionais.
guia="Roda lentamente a placa em várias orientações, sem esticar o cabo.";
a=registoEnsaio(modo,porta,"20261224_180159_296",60,guia);
figure('Name','Campo magnético antes da calibração');
plot(a.t_s,[a.Mx_al a.My_al a.Mz_al]); grid on
xlabel('Tempo (s)'); ylabel('Campo (contagens)'); legend('X','Y','Z');
b=registoEnsaio(modo,porta,"20261225_125842_081",90,guia);
calibrarMagnetometro(a); calibrarMagnetometro(b);
%% 2. Problema. Uma norma estável não garante o rumo correto.
d=registoEnsaio(modo,porta,"20261225_131154_379",40, ...
    "Repouso 3 s. Roda na horizontal à direita, centro, esquerda e centro.");
comparacao.primeiro=compararCalibracaoMag(a,d);
[comparacao.segundo,elip]=compararCalibracaoMag(b,d);
M=([d.Mx_al d.My_al d.Mz_al]-elip.offset)*elip.S;
ang=rad2deg(unwrap(atan2(-M(:,2),M(:,1))));
t=d.t_s-d.t_s(1); gz=d.Gz_dps;
giro=cumtrapz(t,gz-mean(gz(t<3)));
fprintf('Amplitude em graus | elipsoide %.2f | giro %.2f\n',max(ang)-min(ang),max(giro)-min(giro));
%% 3. Solução. Ajustar o centro e a transformação XY em quatro direções.
if string(modo)=="esp32"
    [resumo,modelo,registos]=ensaioRumoXY(porta);
else
    pasta=fullfile(fileparts(mfilename('fullpath')),'dados');
    s=load(fullfile(pasta,'rumoXY_20261225_132929_086.mat'),'resumo','registos');
    resumo=s.resumo; registos=s.registos;
    X=zeros(8,2);
    for j=1:8
        r=s.registos{j}; X(j,:)=mean([r.Mx_al r.My_al],1,'omitnan');
    end
    c1=(X(1,:)+X(3,:))/2; c2=(X(2,:)+X(5,:))/2;
    B=[X(1,:)-X(3,:);X(2,:)-X(5,:)]/2;
    modelo=struct('centro',(c1+c2)/2,'B',B,'condB',cond(B),'distCentros',norm(c1-c2));
    assert(rcond(B)>1e-8,'Direções insuficientes.');
    U=(X-modelo.centro)/B;
    resumo.Rumo_deg=atan2d(U(:,2),U(:,1));
    resumo.Dif_deg=mod(resumo.Rumo_deg-resumo.Alvo_deg+180,360)-180;
end
modelo.tolerancia=toleranciaXY(modelo,registos);
%% 4. Validação. As diagonais e os regressos ficaram fora do ajuste.
disp(resumo([6 7 4 8],:));
figure('Name','Rumo em oito posições'); bar([resumo.Alvo_deg resumo.Rumo_deg]);
xlabel('Posição'); ylabel('Rumo (graus)'); legend('Alvo nominal','XY'); grid on
end
