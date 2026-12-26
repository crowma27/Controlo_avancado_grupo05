function [resumo,modelo,registos] = ensaioRumoXY(porta)
% +Z para cima. Angulos absolutos vistos de cima, positivos para a esquerda.
% O centro do modulo fica sobre a mesma cruz. Nao integrar entre registos.
if nargin==0, porta=""; end
assert(string(porta)~="simular","Usa a placa real.");
alvo=[0;90;180;0;-90;-45;45;0];
guia=["frente";"esquerda";"tras (mais 90 para a esquerda)"; ...
    "frente (desfaz a volta para a direita)";"direita"; ...
    "diagonal frente-direita";"diagonal frente-esquerda";"frente"];
n=numel(alvo);
M=nan(n,3); ruido=nan(n,1); registos=cell(n,1);
base=fullfile(fileparts(fileparts(mfilename('fullpath'))),'dados', ...
    "rumoXY_"+string(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))+".mat");
for k=1:n
    while true
        fprintf('\n%d/%d | %g graus | aponta a marca para %s.\n',k,n,alvo(k),guia(k));
        input('Placa horizontal e parada. Enter para medir. Mantem ate ao proximo aviso.','s');
        pause(1);
        d=adquirirIMU(3,porta);
        X=[d.Mx_al d.My_al d.Mz_al];
        G=[d.Gx_dps d.Gy_dps d.Gz_dps];
        if height(d)<145 || any(diff(d.k)~=1) || any(d.estado~=0) || ...
                any(~isfinite([X G]),'all') || d.t_s(end)-d.t_s(1)<2.9
            fprintf('Leitura incompleta. Repetir esta posicao.\n');
            continue
        end
        if max(std(G,0,1))>1 || any(abs(mean(G,1)-[2 2.6 .15])>2)
            resposta=input('Possivel movimento. Enter repete, a aceita. ','s');
            if ~strcmpi(resposta,'a'), continue; end
        end
        M(k,:)=mean(X,1);
        ruido(k)=norm(std(X(:,1:2),0,1));
        registos{k}=d;
        save(base,'alvo','registos','M','ruido');
        break
    end
end
% As quatro direcoes cardeais determinam o modelo. Reservar diagonais e regressos.
X=M(:,1:2);
c1=(X(1,:)+X(3,:))/2;
c2=(X(2,:)+X(5,:))/2;
c=(c1+c2)/2;
B=[(X(1,:)-X(3,:))/2;(X(2,:)-X(5,:))/2];
modelo=struct('centro',c,'B',B,'distCentros',norm(c1-c2),'condB',cond(B));
fprintf('Distancia entre centros %.2f contagens | cond(B) %.2f\n',modelo.distCentros,modelo.condB);
ang=nan(n,1);
if rcond(B)>1e-8
    U=(X-c)/B;
    ang=atan2d(U(:,2),U(:,1));
    ang(vecnorm(U,2,2)<1e-8)=NaN;
else
    warning('Direcoes insuficientes para estimar o rumo.');
end
erro=mod(ang-alvo+180,360)-180;
uso=repmat("ajuste",n,1);
uso([4 8])="regresso";
uso([6 7])="diagonal";
resumo=table(uso,alvo,M(:,1),M(:,2),M(:,3),ruido,ang,erro, ...
    'VariableNames',{'Uso','Alvo_deg','Mx','My','Mz','RuidoXY','Rumo_deg','Dif_deg'});
save(base,'resumo','modelo','-append');
disp(resumo)
fprintf('Resumo guardado em %s\n',base);
end
