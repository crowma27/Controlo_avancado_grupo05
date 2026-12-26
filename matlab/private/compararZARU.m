function [resumo,patamares,curvas] = compararZARU()
% Estimador escalar do bias de Gz. Sem magnetometro, sem impor yaw zero.
pasta=fullfile(fileparts(fileparts(mfilename('fullpath'))),'dados');
ficheiros=["imu_20261225_131154_379.csv","imu_20261225_140639_977.csv"];
dur=[40 120]; curvas=cell(2,1); valores=zeros(2,6);
janelas=[23 43;53 63;73 98;108 120]; delta=zeros(4,2);
figure('Name','Bias fixo e ZARU','Color','w'); tiledlayout(2,2);
for j=1:2
    d=readtable(fullfile(pasta,ficheiros(j)));
    r=estimarZARU(d,dur(j)); curvas{j}=r;
    t=r.t; fixo=r.fixo; zaru=r.zaru; bias=r.bias; atualiza=r.atualiza;
    Y=[fixo zaru];
    valores(j,:)=[dur(j) nnz(atualiza) bias(1) bias(end) mean(Y(t>=dur(j)-5,:),1)];
    if j==2
        for h=1:4
            l=janelas(h,1); f=janelas(h,2);
            delta(h,:)=mean(Y(t>=f-3 & t<f,:),1)-mean(Y(t>=l & t<l+3,:),1);
        end
    end
    nexttile(j); plot(t,Y); grid on; title(sprintf('%d s',dur(j)));
    ylabel('Rumo (graus)'); legend('Bias fixo','ZARU','Location','best');
    nexttile(j+2); plot(t,bias); hold on; yline(bias(1),'--');
    plot(t(atualiza),bias(atualiza),'.'); grid on; ylabel('Bias (graus/s)'); xlabel('Tempo (s)');
end
resumo=array2table(valores,'VariableNames',{'Tempo_s','Atualizacoes','BiasInicial','BiasFinal','Final5Fixo','Final5ZARU'});
patamares=array2table([janelas delta],'VariableNames',{'Inicio_s','Fim_s','DeltaFixo','DeltaZARU'});
disp(resumo); disp(patamares)
end
