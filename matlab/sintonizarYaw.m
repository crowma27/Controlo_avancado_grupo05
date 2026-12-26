function [tabelaR,tabelaQ] = sintonizarYaw()
% Sensibilidade no ensaio de 40 s. Mantem P0, janela inicial e limite NIS.
pasta=fullfile(fileparts(mfilename('fullpath')),'dados');
d=readtable(fullfile(pasta,'imu_20261225_131154_379.csv'));
[r,~,p]=kalmanYaw(d);
f=[0.01;0.1;1;10;100];
tr=zeros(numel(f),6); tq=tr;
for j=1:numel(f)
    [tr(j,:),yr]=ensaio(r,p,d.Gz_dps,f(j),1);
    [tq(j,:),yq]=ensaio(r,p,d.Gz_dps,1,f(j));
    if f(j)==1
        i=isfinite(r.yaw);
        assert(max(abs(yr(i)-r.yaw(i)))<1e-7 && ...
            max(abs(yq(i)-r.yaw(i)))<1e-7,'Divergencia face ao filtro nominal.');
    end
end
nomes={'Fator','Rejeitadas','GanhoMediano','Patamar1_deg','Patamar2_deg','Regresso_deg','BiasFinal_dps'};
tabelaR=array2table([f tr],'VariableNames',nomes);
tabelaQ=array2table([f tq],'VariableNames',nomes);
disp('Variacao de R'); disp(tabelaR)
disp('Variacao de Q'); disp(tabelaQ)
figure('Name','Sensibilidade do yaw','Color','w');
tiledlayout(3,1);
for j=[1 2 5]
    nexttile
    semilogx(f,tr(:,j),'-o',f,tq(:,j),'-s'); grid on; xticks(f)
    ylabel(nomes{j+1},'Interpreter','none')
    if j==1, legend('Variar R','Variar Q','Location','best'); end
end
xlabel('Fator multiplicativo')
end

function [linha,y]=ensaio(r,p,w,fr,fq)
t=r.t; m=find(isfinite(r.ganho),1)-1;
x=[0;p.b0]; P=diag([p.R p.varG/m]); R=fr*p.R;
y=nan(size(t)); y(m)=0; ganho=nan(size(t));
for k=m+1:numel(t)
    h=t(k)-t(k-1); A=[1 -h;0 1];
    x=A*x+[h*w(k-1);0];
    P=A*P*A'+fq*diag([h^2*p.varG h*p.sigmaB^2]);
    nu=mod(r.mag(k)-x(1)+180,360)-180;
    S=P(1,1)+R;
    if isfinite(nu) && nu^2<=p.limiteNIS*S
        K=P(:,1)/S; ganho(k)=K(1);
        x=x+K*nu;
        F=eye(2)-K*[1 0]; P=F*P*F'+K*R*K';
    end
    y(k)=x(1);
end
linha=[numel(t)-m-nnz(isfinite(ganho)), median(ganho,'omitnan'), ...
    mean(y(t>=9 & t<12)), mean(y(t>=22 & t<24)), mean(y(t>=35 & t<40)), x(2)];
end
