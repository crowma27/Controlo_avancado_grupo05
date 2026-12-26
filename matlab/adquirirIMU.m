function dados = adquirirIMU(duracao, porta, guiaPitch, marcador)
% adquirirIMU(30)                 USB, detecao automatica em Linux
% adquirirIMU(30,"/dev/ttyACM0") Porta especifica
% adquirirIMU(3,"simular")       Teste local com dados artificiais
arguments
    duracao (1,1) double {mustBeInteger,mustBePositive,mustBeLessThanOrEqual(duracao,3600)}
    porta (1,1) string = ""
    guiaPitch (1,1) logical = false
    marcador = []
end
manual = isa(marcador,'function_handle');
assert(~manual || ~guiaPitch,'Selecionar apenas um guia.');
% Guia opcional sincronizado com os instantes recebidos do ESP32.
if guiaPitch
    assert(duracao==32,'O protocolo de pitch dura 32 s.');
    instantes = [0 4 7 11 14 18 21 25 28];
    avisos = ["Manter na horizontal", "Elevar a ponta +X ate -45 graus", ...
        "Manter -45 graus", "Voltar a horizontal", "Manter na horizontal", ...
        "Elevar a ponta -X ate +45 graus", "Manter +45 graus", ...
        "Voltar a horizontal", "Manter na horizontal ate ao fim"];
    aviso = 1;
end
simulado = porta == "simular";
pasta = fullfile(fileparts(mfilename('fullpath')),'dados');
if simulado
    pasta = fullfile(pasta,'simulados');
end
if ~isfolder(pasta), mkdir(pasta); end
if ~simulado && porta == ""
    portas = serialportlist("available");
    portas = portas(startsWith(portas,"/dev/ttyACM") | startsWith(portas,"/dev/ttyUSB"));
    if numel(portas) ~= 1
        error('Verifica serialportlist("available") e indica a porta como segundo argumento.');
    end
    porta = portas(1);
end

if simulado
    fprintf('SIMULACAO LOCAL. Sem ligacao ao sensor.\n');
else
    s = serialport(porta,115200,"Timeout",3);
    configureTerminator(s,"LF");
    fechar = onCleanup(@() parar(s));
    pause(2); % Pode ocorrer reset ao abrir a porta
    flush(s,"input");
    writeline(s,"S");
    espera = tic;
    pronto = false;
    while toc(espera) < 6
        msg = readline(s);
        if isempty(msg), continue; end
        msg = strip(string(msg));
        if startsWith(msg,"ERRO"), error('%s',msg); end
        if msg == "IMU50", pronto = true; break; end
    end
    if ~pronto, error('Sem resposta IMU50. Confirma o firmware e a porta.'); end
end

% Usar o tempo do ESP32, independentemente do atraso da ligacao USB.
if manual
    fprintf('Registo continuo. Segue as instrucoes na janela do ensaio.\n');
    marcas = zeros(50*duracao+100,2);
else
    fprintf('A iniciar uma aquisicao de %d s.\n',duracao);
end
R = zeros(50*duracao+100,13);
n = 0; rejeitadas = 0; k = 0; relogio = tic;
while true
    if simulado
        % Campo nativo (-150,42,-220). Uma amostra sem magnetometro.
        linha = sprintf('%d,%d,%d,%d,0,0,16384,131,-262,0,-150,42,-220',...
            k,20000*k,20000*(k>0),4*(k==2));
        k = k+1;
    else
        if toc(relogio) > duracao+8, break; end
        linha = readline(s);
        if isempty(linha), break; end
    end
    v = str2double(split(strip(string(linha)),",")).';
    if numel(v)~=13 || any(~isfinite(v)) || any(v~=fix(v)) || ...
            any(v(1:4)<0) || v(4)>15 || any(abs(v(5:end))>32768) || ...
            (n>0 && (v(1)<=R(n,1) || v(2)<=R(n,2)))
        rejeitadas = rejeitadas+1;
        continue
    end
    if v(2)>=duracao*1e6, break; end
    n = n+1;
    R(n,:) = v;
    if manual
        drawnow limitrate
        [etapa,ref,terminar] = marcador(v(2)/1e6);
        marcas(n,:) = [etapa ref];
        if terminar, break; end
    end
    if guiaPitch && aviso<=numel(instantes) && v(2)>=1e6*instantes(aviso)
        fprintf('%2d s | %s\n',instantes(aviso),avisos(aviso));
        drawnow limitrate
        aviso = aviso+1;
    end
end
if ~simulado, clear fechar s; end
if n<2, error('Sem dados suficientes. Verifica a ligacao e o programa no ESP32.'); end
R = R(1:n,:);

% Conservar as contagens originais e marcar falhas por dispositivo.
dados = array2table(R,'VariableNames',{'k','t_us','dt_us','estado',...
    'Ax_raw','Ay_raw','Az_raw','Gx_raw','Gy_raw','Gz_raw','Mx_raw','My_raw','Mz_raw'});
imuOK = bitand(R(:,4),1)==0;
magOK = bitand(R(:,4),14)==0;
dados{~imuOK,5:10} = NaN;
dados{~magOK,11:13} = NaN;
t = dados.t_us/1e6;
A = dados{:,5:7}/16384;
G = dados{:,8:10}/131;
M = [dados.My_raw dados.Mx_raw -dados.Mz_raw];
dados.t_s = t;
dados.dt_s = dados.dt_us/1e6;
dados.dt_s(dados.dt_us==0) = NaN;
nomes = {'Ax_g','Ay_g','Az_g','Gx_dps','Gy_dps','Gz_dps','Mx_al','My_al','Mz_al'};
dados = [dados array2table([A G M],'VariableNames',nomes)];
if manual
    % Guardar as janelas de avaliacao no mesmo CSV e MAT da aquisicao.
    dados.Patamar = marcas(1:n,1);
    dados.Ref_deg = marcas(1:n,2);
end
base = fullfile(pasta,"imu_"+string(datetime('now','Format','yyyyMMdd_HHmmss_SSS')));
save(base+".mat",'dados','porta','duracao','rejeitadas','simulado');
writetable(dados,base+".csv");
fprintf('Guardado em %s (.mat e .csv)\n',base);

dt = diff(dados.t_us)/1000;
fprintf('Linhas: %d | completas: %d | rejeitadas: %d | lacunas de indice: %d\n',...
    n,nnz(imuOK & magOK),rejeitadas,dados.k(end)+1-n);
fprintf('Tempo registado: %.3f s | dt entre linhas min/medio/max: %.3f / %.3f / %.3f ms\n',...
    t(end)-t(1),min(dt),mean(dt),max(dt));
fprintf('Giroscopio X Y Z (graus/s)\n');
disp(array2table([mean(G,1,'omitnan');std(G,0,1,'omitnan');var(G,0,1,'omitnan')],...
    'VariableNames',{'X','Y','Z'},'RowNames',{'Media','Desvio_padrao','Variancia'}));
if manual
    parcial = dados.Patamar(end)~=-1 || dados.k(end)+1~=n;
else
    parcial = t(end)<duracao-0.05 || n<duracao*50-1;
end
if parcial || rejeitadas>0 || any(~imuOK | ~magOK)
    warning('Registo parcial ou com falhas. Verifica estado e k antes de calibrar.');
end

figure('Name','IMU - aquisicao','Color','w');
tiledlayout(4,1,'TileSpacing','compact');
series = {A,G,M,[NaN;dt]};
rotulos = {'A (g)','G (graus/s)','M alinhado (contagens)','Intervalo (ms)'};
for i=1:4
    nexttile; plot(t,series{i}); grid on; ylabel(rotulos{i});
    if i<4, legend('X','Y','Z','Location','eastoutside'); end
end
xlabel('Tempo do ESP32 (s)');
if simulado, sgtitle('Dados simulados'); end
end

function parar(s)
try
    writeline(s,"P");
catch
    warning('A porta foi desligada antes de enviar P.');
end
end
