function [resultado,resumo,parametros] = kalmanYaw(d,modelo,janela)
% Yaw relativo horizontal. Primeiros segundos em repouso. Z para cima.
p=fullfile(fileparts(mfilename('fullpath')),'dados');
if nargin<1, d=readtable(fullfile(p,'imu_20261225_131154_379.csv')); end
if nargin<2
    s=load(fullfile(p,'rumoXY_20261225_132929_086.mat'),'modelo');
    modelo=s.modelo;
end
if nargin<3, janela=3; end
t=d.t_s-d.t_s(1); w=d.Gz_dps;
M=[d.Mx_al d.My_al];
assert(all(diff(t)>0) && all(diff(d.k)==1) && all(d.estado==0) && ...
    all(isfinite([M w t]),'all') && rcond(modelo.B)>1e-8,'Verificar registo e modelo XY.');
U=(M-modelo.centro)/modelo.B;
rho=vecnorm(U,2,2);
inicio=t<janela; m=nnz(inicio);
assert(m>=10 && m<height(d) && max(abs(w(inicio)))<3 && all(rho(inicio)>0), ...
    'Verificar janela de repouso e campo inicial.');
wrap=@(a) mod(a+180,360)-180;
ang=atan2d(U(:,2),U(:,1));
ref=mean(rad2deg(unwrap(deg2rad(ang(inicio)))));
mag=wrap(ang-ref); mag(rho==0)=NaN;
b0=mean(w(inicio)); R=var(mag(inicio)); varG=var(w(inicio));
assert(R>0,'Variancia magnetica nula.');
sigmaB=0.01; % hipotese inicial, (graus/s)/sqrt(s)
gyro=cumtrapz(t,w-b0); gyro=gyro-mean(gyro(inicio));
% Dois filtros independentes, um aceita todas as observacoes definidas.
limites=[Inf 9]; N=numel(t);
Y=nan(N,2); B=Y; E=Y; L=Y; aceita=false(N,2);
for j=1:2
    x=[0;b0]; P=diag([R varG/m]); Y(m,j)=0; B(m,j)=b0;
    for k=m+1:N
        h=t(k)-t(k-1); A=[1 -h;0 1];
        % (1) e (2) Previsão com a leitura anterior no filtro inicial.
        x=A*x+[h*w(k-1);0];
        P=A*P*A'+diag([h^2*varG h*sigmaB^2]);
        E(k,j)=wrap(mag(k)-x(1));
        % S combina a incerteza angular prevista e o ruído magnético. Sem aceitação, o ganho fica a zero.
        S=P(1,1)+R; L(k,j)=0;
        if isfinite(E(k,j)) && E(k,j)^2<=limites(j)*S
            % (3) a (5) K corresponde ao vetor L_k dos slides. L guarda o ganho angular.
            K=P(:,1)/S;
            x=x+K*E(k,j);
            F=eye(2)-K*[1 0]; P=F*P*F'+K*R*K';
            aceita(k,j)=true; L(k,j)=K(1);
        end
        Y(k,j)=x(1); B(k,j)=x(2);
    end
end
resultado=table(t,gyro,mag,rho,Y(:,1),Y(:,2),B(:,2),E(:,2),L(:,2),aceita(:,2), ...
    'VariableNames',{'t','gyro','mag','rho','normal','yaw','bias','inovacao','ganho','aceita'});
parametros=struct('R',R,'varG',varG,'b0',b0,'sigmaB',sigmaB,'limiteNIS',9);
resumo=table(["Normal";"Com rejeicao"],sum(aceita,1)',N-m-sum(aceita,1)', ...
    Y(end,:)',B(end,:)','VariableNames',{'Filtro','Aceites','Rejeitadas','Final_deg','BiasFinal_dps'});
fprintf('R %.5f deg^2 | varG %.6f (deg/s)^2 | bias inicial %.5f deg/s\n',R,varG,b0);
disp(resumo)
figure('Name','Yaw horizontal','Color','w');
tiledlayout(3,1); nexttile
plot(t,[mag gyro Y]); grid on; ylabel('Yaw relativo (graus)');
legend('Magnetometro','Giro','KF normal','KF com rejeicao','Location','best');
nexttile
plot(t,B); grid on; ylabel('Bias Z (graus/s)');
legend('KF normal','KF com rejeicao','Location','best');
nexttile
plot(t,E(:,2)); hold on
i=(1:N)'>m & ~aceita(:,2); plot(t(i),E(i,2),'r.');
grid on; ylabel('Inovacao (graus)'); xlabel('Tempo (s)');
legend('Inovacao','Rejeitada');
end
