function [resumo, offset, escala] = recolherSeisFaces(porta)
% Recolha guiada em repouso. Usar com imu_matlab.ino e adquirirIMU.m.
% Exemplo: [resumo, offset, escala] = recolherSeisFaces();
% Correcao em g: A_corr = (A_medida - offset) ./ escala;
if nargin == 0, porta = ""; end
porta = string(porta);
if porta == "simular", error('Usa uma placa real para esta recolha.'); end
faces = ["+Z";"-Z";"+X";"-X";"+Y";"-Y"];
eixo = [3 3 1 1 2 2];
sinal = [1 -1 1 -1 1 -1];
pasta = fullfile(fileparts(fileparts(mfilename('fullpath'))),'dados');
if ~isfolder(pasta), mkdir(pasta); end
base = fullfile(pasta,"faces_"+string(datetime('now','Format','yyyyMMdd_HHmmss_SSS')));
medias = nan(6,3); desvios = nan(6,3); N = zeros(6,1);
registos = cell(6,1);
for i=1:6
    while true
        sentido = 'teto';
        if sinal(i)<0, sentido = 'chao'; end
        fprintf('\n%d/6 | %s: aponta a seta %s para o %s.\n',i,faces(i),...
            extractAfter(faces(i),1),sentido);
        input('Apoia a placa, deixa estabilizar e carrega em Enter.','s');
        pause(2);
        d = adquirirIMU(5,porta);
        A = [d.Ax_g d.Ay_g d.Az_g];
        if any(~isfinite(A(:))) || any(diff(d.k)~=1) || d.k(1)~=0 || ...
                d.t_s(end)<4.95 || height(d)<249
            fprintf('Registo incompleto. Verifica as ligacoes e repete esta face.\n');
            continue
        end
        u = mean(A,1); sd = std(A,0,1);
        fprintf('Media [g]: %.4f %.4f %.4f | Desvio [g]: %.4f %.4f %.4f\n',u,sd);
        % Triagem inicial de orientacao e estabilidade, ajustavel.
        outros = setdiff(1:3,eixo(i));
        if abs(u(eixo(i))-sinal(i))>0.15 || max(abs(u(outros)))>0.12 || max(sd)>0.02
            fprintf('Verifica a orientacao e a estabilidade. Repetir apenas esta face.\n');
            continue
        end
        registos{i} = d;
        medias(i,:) = u; desvios(i,:) = sd; N(i) = height(d);
        save(base+".mat",'faces','registos','medias','desvios','N');
        break
    end
end
% Para cada eixo, comparar a face positiva e a negativa.
pos = [medias(3,1) medias(5,2) medias(1,3)];
neg = [medias(4,1) medias(6,2) medias(2,3)];
offset = (pos+neg)/2;
escala = (pos-neg)/2;
resumo = table(faces,N,medias(:,1),medias(:,2),medias(:,3),...
    desvios(:,1),desvios(:,2),desvios(:,3),'VariableNames',...
    {'Face','N','Ax_g','Ay_g','Az_g','StdX_g','StdY_g','StdZ_g'});
save(base+".mat",'resumo','offset','escala','-append');
writetable(resumo,base+".csv");
disp(resumo)
fprintf('Offset [g] X Y Z: %.6f %.6f %.6f\n',offset);
fprintf('Escala X Y Z: %.6f %.6f %.6f\n',escala);
fprintf('Resultados: %s (.mat e .csv)\n',base);
end
