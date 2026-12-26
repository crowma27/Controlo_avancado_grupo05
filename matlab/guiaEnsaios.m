% GUIA DE ENSAIOS | Abrir a pasta matlab e executar uma secção de cada vez.
% Por omissão, usa os registos do relatório, sem placa nem porta série.
% Para repetir com a placa, carregar testes/imu_matlab/imu_matlab.ino,
% fechar o monitor série e mudar "dados" para "esp32" na secção 1.
% Voltar a carregar testes/imu_ble/imu_ble.ino para jogar no MuJoCo.
%% 1. Selecionar a fonte. É necessário executar esta secção primeiro.
modo="dados";
porta=""; % Deteção automática em Linux ou "/dev/ttyACM0".
%% 2. Giroscópio | secção 4 do relatório
[resumoG,bias,curvasG]=testeGiroscopio(modo,porta);
%% 3. Acelerómetro | secção 5
[resumoA,offset,escala]=testeAcelerometro(modo,porta);
%% 4. Magnetómetro | secções 6 e 7
% Os avisos de cobertura 3D dos dados originais fazem parte do diagnóstico.
[resumoM,modelo,comparacao]=testeMagnetometro(modo,porta);
%% 5. Pitch | secções 8 a 11. Usar a calibração da secção 3 deste guia.
[pitch,parametros,patamares]=testePitch(modo,porta,offset,escala);
%% 6. Yaw | secções 12 a 14. Usar o modelo da secção 4 deste guia.
[yaw,resumoYaw]=testeYaw(modo,porta,modelo);
% Em modo esp32 os ensaios dinâmicos duram 15 s e 40 s.
% Os ensaios adicionais de 32 e 120 s são apresentados no modo dados.
% Para repetir o ensaio longo com a calibração original usar validarYaw120().
% Para rever a sintonia nos dados originais usar sintonizarPitch() e sintonizarYaw().
% O teste extra de horizontalidade da secção 14 é feito no firmware C++.
