function [seguro,yaw,aceita,ganho,nu,rho,usar,inicial,mag]=corrigirRumo(d,r,modelo,lim)
% lim=Inf aplica só o teste da inovação. Com limite finito testa também a norma.
% O campo corrige apenas o ângulo. O desvio é obtido por estimarZARU.
t=r.t; m=nnz(t<3); N=numel(t);
assert(isequal(t,d.t_s-d.t_s(1)) && rcond(modelo.B)>1e-8,'Verificar registo ou modelo.');
U=([d.Mx_al d.My_al]-modelo.centro)/modelo.B;
rho=vecnorm(U,2,2);
valido=all(isfinite(U),2) & vecnorm(U,2,2)>0 & bitand(d.estado,14)==0;
assert(all(valido(1:m)),'Referencia magnetica incompleta.');
ang=atan2d(U(:,2),U(:,1));
ref=mean(rad2deg(unwrap(deg2rad(ang(1:m)))));
mag=mod(ang-ref+180,360)-180; mag(~valido)=NaN;
R=var(mag(1:m)); V=var(d.Gz_dps(1:m)); P=diag([R V/m]);
assert(R>0 && V>0,'Rever variancias iniciais.');
yaw=r.zaru; aceita=false(N,1); ganho=nan(N,1); nu=ganho;
for k=m+1:N
    h=t(k)-t(k-1); A=[1 -h;0 1];
    yaw(k)=yaw(k-1)+(r.zaru(k)-r.zaru(k-1));
    P=A*P*A'+diag([V*h^2 0.01^2*h]);
    if r.atualiza(k)
        % O bias ja foi atualizado por estimarZARU. Propagar a covariancia.
        K=[0;P(2,2)/(P(2,2)+V/25)];
        F=eye(2)-K*[0 1]; P=F*P*F'+K*(V/25)*K';
    end
    nu(k)=mod(mag(k)-yaw(k)+180,360)-180;
    S=P(1,1)+R; ganho(k)=0;
    if valido(k) && abs(rho(k)-1)<=lim && nu(k)^2<=9*S
        K=[P(1,1)/S;0]; % Impedir que o magnetometro altere o bias.
        yaw(k)=yaw(k)+K(1)*nu(k);
        F=eye(2)-K*[1 0]; P=F*P*F'+K*R*K';
        ganho(k)=K(1); aceita(k)=true;
    end
end
inicial=mean(rho(1:m));
usar=abs(inicial-1)<=lim;
seguro=r.zaru;
if usar, seguro=yaw; end
end
