function [resumo,dados,curvas] = validarYaw120(dados)
% Sem argumentos recolhe 120 s. Com tabela reanalisa o registo guardado.
pasta=fullfile(fileparts(mfilename('fullpath')),'dados');
s=load(fullfile(pasta,'rumoXY_20261225_132929_086.mat'),'modelo');
inst=[0 10 15 45 50 65 70 100 105 115 119.9];
txt=["Frente. Fica parado" "Roda para a DIREITA 90 graus" "Mantem a direita" ...
    "Volta para a FRENTE" "Mantem a frente" "Roda para a ESQUERDA 90 graus" ...
    "Mantem a esquerda" "Volta para a FRENTE" "Mantem a frente" ...
    "Mais 5 segundos parado" "Fim"];
refs=[0 NaN -90 NaN 0 NaN 90 NaN 0 0 0]; ultimo=0;
if nargin==0
    input('Z para cima, marca para a frente. Enter para iniciar.','s');
    dados=adquirirIMU(120,"",false,@guia);
end
t=dados.t_s-dados.t_s(1);
assert(t(end)>=119.8 && dados.t_s(1)<0.05,'Registo incompleto. Verifica a aquisicao.');
[r,~,p]=kalmanYaw(dados,s.modelo,3);
m=find(isfinite(r.ganho),1)-1;
x=[0;p.b0]; P=diag([p.R p.varG/m]);
reduzido=nan(size(t)); reduzido(m)=0; aceita=false(size(t));
for k=m+1:numel(t)
    h=t(k)-t(k-1); A=[1 -h;0 1];
    x=A*x+[h*dados.Gz_dps(k-1);0];
    P=A*P*A'+0.01*diag([h^2*p.varG h*p.sigmaB^2]);
    nu=mod(r.mag(k)-x(1)+180,360)-180;
    S=P(1,1)+p.R;
    if isfinite(nu) && nu^2<=p.limiteNIS*S
        K=P(:,1)/S; x=x+K*nu;
        F=eye(2)-K*[1 0]; P=F*P*F'+K*p.R*K';
        aceita(k)=true;
    end
    reduzido(k)=x(1);
end
curvas=r; curvas.yaw001=reduzido; curvas.aceita001=aceita;
janelas=[18 43 -90;53 63 0;73 98 90;108 120 0];
val=zeros(4,8);
for j=1:4
    a=janelas(j,1); b=janelas(j,2); i=t>=a & t<b;
    z=[r.yaw reduzido];
    delta=mean(z(i & t>=b-3,:),1)-mean(z(i & t<a+3,:),1);
    val(j,:)=[mean(z(i,:),1) delta 100*mean(~[r.aceita(i) aceita(i)],1) ...
        std(dados.Gz_dps(i)) max(abs(dados.Gz_dps(i)-p.b0))];
end
resumo=array2table([janelas val],'VariableNames',{'Inicio','Fim','Alvo_deg',...
    'MediaQ','MediaQ001','DeltaQ','DeltaQ001','RejQ_pct','RejQ001_pct','StdGz','PicoGz'});
disp(resumo)
fprintf('R %.5f | bias %.5f | regresso medio 115-120 s: Q %.3f | 0.01Q %.3f graus\n',...
    p.R,p.b0,mean(r.yaw(t>=115)),mean(reduzido(t>=115)));
if any(resumo.PicoGz>3), warning('Movimento possivel nos patamares. Verifica PicoGz.'); end
figure('Name','Validacao independente do yaw','Color','w');
tiledlayout(2,1); nexttile
plot(t,[r.mag r.gyro r.yaw reduzido]); grid on; ylabel('Yaw (graus)');
legend('Magnetometro','Giro','Q','0.01Q','Location','best')
nexttile
plot(t,reduzido-r.yaw); grid on; xlabel('Tempo (s)'); ylabel('0.01Q - Q (graus)');
    function [etapa,ref,terminar]=guia(seg)
        etapa=find(inst<=seg,1,'last');
        if etapa~=ultimo
            fprintf('%3.0f s | %s\n',inst(etapa),txt(etapa));
            ultimo=etapa;
        end
        ref=refs(etapa); terminar=false;
        if etapa==numel(inst), etapa=-1; end
    end
end
