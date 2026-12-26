function [resumo,patamares,curvas] = compararYawSeparado()
% Compara os mesmos incrementos ZARU com e sem correcao magnetica do rumo.
[~,~,curvas]=compararZARU();
pasta=fullfile(fileparts(fileparts(mfilename('fullpath'))),'dados');
s=load(fullfile(pasta,'rumoXY_20261225_132929_086.mat'),'modelo');
nomes=["imu_20261225_131154_379.csv","imu_20261225_140639_977.csv"];
dur=[40 120]; dadosResumo=zeros(2,7);
jan=[23 43;53 63;73 98;108 120]; valores=zeros(4,4);
figure('Name','Yaw com ganhos separados','Color','w'); tiledlayout(2,2);
for j=1:2
    d=readtable(fullfile(pasta,nomes(j)));
    r=curvas{j}; t=r.t; m=nnz(t<3); N=numel(t);
    [~,yaw,aceita,ganho,nu,~,~,~,mag]=corrigirRumo(d,r,s.modelo,Inf);
    r.yaw=yaw; r.mag=mag; r.aceita=aceita; r.inovacao=nu; r.ganho=ganho;
    curvas{j}=r;
    fim=t>=dur(j)-5;
    dadosResumo(j,:)=[dur(j) nnz(aceita) N-m-nnz(aceita) r.bias(end) ...
        mean(r.fixo(fim)) mean(r.zaru(fim)) mean(yaw(fim))];
    if j==2
        for n=1:4
            a=jan(n,1); b=jan(n,2); i=t>=a & t<b;
            Z=[r.zaru yaw];
            valores(n,:)=[nnz(aceita(i)) nnz(i) mean(Z(i & t>=b-3,:),1)-mean(Z(i & t<a+3,:),1)];
        end
    end
    nexttile(j); plot(t,[r.zaru yaw]); grid on; ylabel('Rumo (graus)');
    title(sprintf('%d s',dur(j))); legend('ZARU','ZARU + mag','Location','best');
    nexttile(j+2); plot(t,yaw-r.zaru); grid on; ylabel('Diferenca (graus)'); xlabel('Tempo (s)');
end
resumo=array2table(dadosResumo,'VariableNames',{'Tempo_s','Aceites','SemCorrecao','BiasFinal','Fixo','ZARU','Separado'});
patamares=array2table([jan valores],'VariableNames',{'Inicio','Fim','Aceites','Total','DeltaZARU','DeltaSeparado'});
disp(resumo); disp(patamares)
end
