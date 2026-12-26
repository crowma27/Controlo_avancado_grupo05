# MATLAB • Ensaios e reprodução dos resultados

## Reproduzir os dados do relatório

Abrir esta pasta matlab como pasta atual no MATLAB. O comando seguinte usa os dados guardados e dispensa o ESP32. Executar sem ter outra cópia do projeto no caminho de pesquisa.

~~~matlab
r = reproduzirProjeto(true);
~~~

Para uma execução mais curta, usar `r = reproduzirProjeto();`. Para estudar uma etapa de cada vez, abrir [guiaEnsaios.m](guiaEnsaios.m), manter o modo "dados" e executar cada secção desde a primeira com **Run Section**. O guia e a reprodução completa são duas formas de consultar os mesmos ensaios.

| Secção do relatório | Chamada independente | O que observar |
|---|---|---|
| 3 | `r = reproduzirProjeto(true);` | Período próximo de 20 ms e índice contínuo |
| 4 | `testeGiroscopio();` | Ângulo final em Y de 80,124° para −0,051° |
| 5 | `testeAcelerometro();` | RMSE da norma antes e depois das seis faces |
| 6 e 7 | `testeMagnetometro();` | Cobertura, comparação dos modelos, diagonais e regressos |
| 8 a 11 | `[pitch,p] = testePitch();` | Acelerómetro, integração, pitch estimado e desvio em Y |
| 11 | `[tr,tq] = sintonizarPitch();` | Variação de R e Q separadamente |
| 12 e 13 | `[yaw,resumo] = testeYaw();` | Divergência do filtro inicial e evolução do desvio |
| 12 | `[tr,tq] = sintonizarYaw();` | Ganhos, rejeições e ângulos por patamar |
| 14 | `disp(r.campo)` após a reprodução | Média dos últimos 5 s de cerca de +0,096° e −5,567° com a seleção no arranque |

O aviso de cobertura 3D limitada é esperado nos registos de calibração. Os alvos impostos à mão são nominais. As figuras do MATLAB podem apresentar uma disposição diferente da do PDF. A verificação adicional de horizontalidade é feita em C++.

## Adquirir com o ESP32

1. Carregar [imu_matlab.ino](../testes/imu_matlab/imu_matlab.ino) e fechar o monitor série.
2. Em guiaEnsaios.m, mudar o modo para "esp32". Deixar porta="" para deteção em Linux ou usar porta="/dev/ttyACM0" se corresponder à placa.
3. Executar as secções pela ordem indicada. As secções de pitch e yaw recebem as calibrações acabadas de calcular. As novas aquisições ficam em dados com data e hora.
4. Para repetir apenas o giroscópio, executar `testeGiroscopio("esp32");`. Para observar os nove canais sem filtragem, executar `d = adquirirIMU(15);`.

Os testes livres do guia duram 15 s para o pitch e 40 s para o yaw. Para os protocolos guiados de 32 e 120 s, usar `ensaioPitch45();` e `validarYaw120();` sem argumentos. Estes dois protocolos usam a calibração original guardada. Para os repetir sem uma nova aquisição, passar a tabela obtida com readtable como argumento.

## Código e dados

- kalmanPitch.m e kalmanYaw.m implementam os filtros de dois estados. Os comentários indicam as equações da secção 9.
- private/estimarZARU.m atualiza o desvio em repouso. private/corrigirRumo.m seleciona a referência magnética. A pasta private contém funções chamadas pelas rotinas principais.
- dados contém os CSV, as médias das seis faces e o MAT com os oito registos de calibração XY. A reprodução usa os nomes originais para evitar que uma aquisição nova altere os resultados do relatório.
- A nova calibração em MATLAB não altera automaticamente o firmware. Para jogar, carregar novamente imu_ble.ino.
