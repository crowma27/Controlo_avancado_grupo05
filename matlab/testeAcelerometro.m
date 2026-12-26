function [resumo,offset,escala] = testeAcelerometro(modo,porta)
% testeAcelerometro() ou testeAcelerometro("esp32")
if nargin<1, modo="dados"; end
if nargin<2, porta=""; end
%% 1. Teste inicial. A norma em repouso deve aproximar-se de 1 g.
ids=["20261224_112641_448","20261224_113845_963","20261224_114030_368"];
duracao=[5 30 30]; reg=cell(3,1);
for j=1:3
    reg{j}=registoEnsaio(modo,porta,ids(j),duracao(j),"Mantém a placa imóvel, Z para cima.");
end
figure('Name','Acelerómetro em repouso');
plot(reg{1}.t_s,reg{1}{:,{'Ax_g','Ay_g','Az_g'}});
grid on; xlabel('Tempo (s)'); ylabel('Aceleração (g)'); legend('X','Y','Z');
%% 2. Solução. Usar as posições opostas para separar desvio e escala.
if string(modo)=="esp32"
    [~,offset,escala]=recolherSeisFaces(porta);
else
    [offset,escala]=lerSeisFaces();
end
assert(all(escala>0),'Verificar a orientação das faces.');
%% 3. Validação. Aplicar a correção a três aquisições fora do ajuste.
erro=zeros(3,2);
figure('Name','Validação da norma');
for j=1:3
    d=reg{j}; A=[d.Ax_g d.Ay_g d.Az_g];
    assert(all(bitand(d.estado,1)==0) && all(isfinite(A),'all'),'Leitura inválida.');
    Ac=(A-offset)./escala;
    norma=[vecnorm(A,2,2) vecnorm(Ac,2,2)];
    erro(j,:)=1000*sqrt(mean((norma-1).^2,1));
    subplot(3,1,j); plot(d.t_s,norma); yline(1,'k--'); grid on
    ylabel('Norma (g)'); legend('Antes','Depois');
end
xlabel('Tempo (s)');
resumo=table(duracao.',erro(:,1),erro(:,2),'VariableNames',{'Tempo_s','Antes_mg','Depois_mg'});
disp(resumo); disp(table(offset,escala));
end
