function r=estimarZARU(d,duracao)
% Estimar o desvio em blocos de repouso sem impor uma orientação ao comando.
t=d.t_s-d.t_s(1); g=[d.Gx_dps d.Gy_dps d.Gz_dps];
a=vecnorm([d.Ax_g d.Ay_g d.Az_g],2,2);
assert(all(diff(t)>0) && all(diff(d.k)==1) && t(end)>duracao-0.1 && ...
    all(isfinite([t g a]),'all') && all(bitand(d.estado,1)==0),'Registo inercial incompleto.');
m=nnz(t<3); g0=mean(g(1:m,:),1); w=g(:,3);
V=var(w(1:m)); P=V/m; N=numel(t); B=25;
assert(V>0 && max(abs(w(1:m)))<3,'Rever repouso inicial.');
bias=repmat(g0(3),N,1); atualiza=false(N,1);
for k=m+1:N
    bias(k)=bias(k-1);
    P=P+0.01^2*(t(k)-t(k-1));
    if mod(k-m,B)~=0, continue; end
    i=k-B+1:k;
    if all(abs(g(i,:)-g0)<1,'all') && all(abs(a(i)-1)<0.04)
        K=P/(P+V/B);
        bias(k)=bias(k)+K*(mean(w(i))-bias(k));
        P=(1-K)*P;
        atualiza(k)=true;
    end
end
% Aplicar a estimativa disponivel no inicio de cada intervalo.
wm=(w(1:end-1)+w(2:end))/2;
fixo=[0;cumsum(diff(t).*(wm-g0(3)))];
zaru=[0;cumsum(diff(t).*(wm-bias(1:end-1)))];
fixo=fixo-mean(fixo(1:m)); zaru=zaru-mean(zaru(1:m));
r=table(t,fixo,zaru,bias,atualiza);
end
