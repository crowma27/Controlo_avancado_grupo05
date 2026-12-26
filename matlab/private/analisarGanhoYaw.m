function [periodos,diagYaw] = analisarGanhoYaw(r,p)
% Diagnostico da variante com rejeicao de kalmanYaw, sem nova aquisicao.
t=r.t; nu=r.inovacao;
m=find(isfinite(r.ganho),1)-1;
assert(~isempty(m) && m>=2,'Falta a janela de inicializacao.');
P=diag([p.R p.varG/m]);
limite=nan(size(t)); previsto=limite;
for i=m+1:numel(t)
    h=t(i)-t(i-1); A=[1 -h;0 1];
    P=A*P*A'+diag([h^2*p.varG h*p.sigmaB^2]);
    S=P(1,1)+p.R;
    limite(i)=sqrt(p.limiteNIS*S);
    K=P(:,1)/S; previsto(i)=K(1);
    if r.aceita(i)
        F=eye(2)-K*[1 0]; P=F*P*F'+K*p.R*K';
    end
end
ativo=isfinite(r.ganho);
rejeita=ativo & ~r.aceita;
assert(all(abs(previsto(r.aceita)-r.ganho(r.aceita))<1e-8),'Parametros incompativeis.');
correcao=r.ganho.*nu; correcao(rejeita)=0;
diagYaw=table(t,nu,limite,previsto,r.ganho,correcao,ativo,rejeita, ...
    'VariableNames',{'t','inovacao','limite','ganhoPrevisto','ganhoAplicado','correcao','ativo','rejeitada'});
bordas=diff([false;rejeita;false]);
a=find(bordas==1); b=find(bordas==-1); n=b-a;
% Destacar apenas blocos de pelo menos um segundo.
ok=b<=numel(t); fim=nan(size(a)); fim(ok)=t(b(ok));
sel=fim-t(a)>=1;
a=a(sel); b=b(sel);
periodos=table(t(a),t(b),n(sel),r.ganho(a-1),r.ganho(b),correcao(b), ...
    'VariableNames',{'Inicio_s','Retoma_s','N','GanhoAntes','GanhoRetoma','Correcao_deg'});
disp(periodos)
figure('Name','Inovacao e ganho de yaw','Color','w');
tiledlayout(2,1);
nexttile
plot(t,nu,t,limite,'k--',t,-limite,'k--'); hold on
plot(t(rejeita),nu(rejeita),'r.'); grid on; ylabel('Inovacao (graus)');
nexttile
plot(t,previsto,'--',t,r.ganho); grid on
ylabel('Ganho angular'); xlabel('Tempo (s)'); legend('Previsto','Aplicado');
end
