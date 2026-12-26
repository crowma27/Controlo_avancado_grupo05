function [resumo,modelo] = compararCalibracaoMag(dadosCal,dadosTeste)
% Sem argumentos compara os cinco CSV. Com duas tabelas usa so esses ensaios.
if nargin==0
    pasta=fullfile(fileparts(fileparts(mfilename('fullpath'))),'dados');
    ids=["180159_296","180939_655","181408_286","181814_346","182202_042"];
    nomes={'Ajuste3D','Horizontal','Repeticao','Percurso1','Caixa'};
    reg=cell(1,numel(ids));
    for k=1:numel(ids)
        reg{k}=readtable(fullfile(pasta,"imu_20261224_"+ids(k)+".csv"));
    end
elseif nargin==2
    reg={dadosCal,dadosTeste};
    nomes={'Ajuste3D','Teste'};
else
    error('Indica duas tabelas ou executa sem argumentos.');
end
% Estimar ambos os modelos exclusivamente no primeiro registo.
M=campo(reg{1});
b=(max(M,[],1)+min(M,[],1))/2;
r=(max(M,[],1)-min(M,[],1))/2;
assert(all(r>0),'Um dos eixos nao varia.');
mu=mean(M,1); s=mean(std(M,0,1));
U=(M-mu)/s;
x=U(:,1); y=U(:,2); z=U(:,3);
% Ajuste algebrico de u''*H*u + v''*u = 1 (u como coluna).
D=[x.^2 y.^2 z.^2 2*x.*y 2*x.*z 2*y.*z x y z];
assert(rank(D)==9,'Faltam orientacoes independentes.');
p=D\ones(size(M,1),1);
H=[p(1) p(4) p(5); p(4) p(2) p(6); p(5) p(6) p(3)];
assert(rcond(H)>1e-10,'Ajuste mal condicionado.');
c=-0.5*(H\p(7:9));
E=H/(1+c'*H*c);
[V,L]=eig(E);
assert(all(diag(L)>0),'O ajuste nao produziu um elipsoide.');
modelo.offset=mu+s*c';
modelo.S=V*diag(sqrt(diag(L)))*V'/s;
% Norma adimensional. O alvo do elipsoide e 1.
val=zeros(numel(reg),3);
for k=1:numel(reg)
    X=campo(reg{k});
    n1=vecnorm((X-b)./r,2,2);
    n2=vecnorm((X-modelo.offset)*modelo.S,2,2);
    val(k,:)=[100*std(n1)/mean(n1),100*std(n2)/mean(n2),mean(n2)];
end
resumo=array2table(val,'VariableNames',{'CV_extremos_pct','CV_elipsoide_pct','NormaMediaElip'},'RowNames',nomes);
disp(resumo)
figure('Name','Comparacao das calibracoes','Color','w');
bar(val(:,1:2)); grid on; xticks(1:numel(reg)); xticklabels(nomes);
ylabel('CV da norma (%)'); legend('Extremos','Elipsoide','Location','best');
end

function M=campo(d)
M=[d.Mx_al d.My_al d.Mz_al];
M=M(all(isfinite(M),2) & bitand(d.estado,14)==0,:);
assert(size(M,1)>=2,'Faltam amostras magneticas validas.');
end
