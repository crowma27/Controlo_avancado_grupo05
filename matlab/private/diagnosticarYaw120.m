function [tabela,curvas] = diagnosticarYaw120(d)
% Reconstroi os dois filtros do ensaio de 120 s e regista os dois biases.
pasta=fullfile(fileparts(fileparts(mfilename('fullpath'))),'dados');
if nargin==0, d=readtable(fullfile(pasta,'imu_20261225_140639_977.csv')); end
assert(d.t_s(end)-d.t_s(1)>119.8,'Registo de 120 s incompleto.');
[r,~,p]=kalmanYaw(d);
t=r.t; m=find(isfinite(r.ganho),1)-1;
x=[0;p.b0]; P=diag([p.R p.varG/m]);
y=nan(size(t)); b=y; ok=false(size(t)); y(m)=0; b(m)=p.b0;
for k=m+1:numel(t)
    h=t(k)-t(k-1); A=[1 -h;0 1];
    x=A*x+[h*d.Gz_dps(k-1);0];
    P=A*P*A'+0.01*diag([h^2*p.varG h*p.sigmaB^2]);
    nu=mod(r.mag(k)-x(1)+180,360)-180;
    S=P(1,1)+p.R;
    if isfinite(nu) && nu^2<=p.limiteNIS*S
        K=P(:,1)/S; x=x+K*nu;
        F=eye(2)-K*[1 0]; P=F*P*F'+K*p.R*K';
        ok(k)=true;
    end
    y(k)=x(1); b(k)=x(2);
end
curvas=r; curvas.yaw001=y; curvas.bias001=b; curvas.aceita001=ok;
intervalos=[18 43;23 43;53 63;73 98;108 120];
Z=[r.gyro r.yaw y]; val=zeros(5,6);
for j=1:5
    a=intervalos(j,1); f=intervalos(j,2); i=t>=a & t<f;
    delta=mean(Z(i & t>=f-3,:),1)-mean(Z(i & t<a+3,:),1);
    val(j,:)=[mean(d.Gz_dps(i)) mean(r.bias(i)) mean(b(i)) delta];
end
tabela=array2table([intervalos val],'VariableNames',{'Inicio','Fim','Gz','BiasQ',...
    'BiasQ001','DeltaGiro','DeltaQ','DeltaQ001'});
disp(tabela)
fprintf('Medias finais (115-120 s), giro / Q / 0.01Q: %.3f %.3f %.3f graus\n',mean(Z(t>=115,:),1));
figure('Name','Deriva do yaw','Color','w'); tiledlayout(2,1);
nexttile; plot(t,Z); ylabel('Yaw (graus)'); grid on; legend('Giro','Q','0.01Q');
nexttile; plot(t,[r.bias b]); hold on
for j=2:5
    plot(intervalos(j,:),val(j,1)*[1 1],'k--','LineWidth',1.5);
end
grid on; ylabel('Bias (graus/s)'); xlabel('Tempo (s)');
legend('Q','0.01Q','Media Gz nos patamares','Location','best');
end
