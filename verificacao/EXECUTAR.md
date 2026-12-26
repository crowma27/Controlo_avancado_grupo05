# Verificação sem placa

Executar os comandos na raiz do projeto. São necessários Python 3.8 e um compilador C++17.

~~~bash
python deploy/deploy_mujoco/test_imu_ble.py
g++ -std=c++17 -O2 verificacao/teste_estimador.cpp -o /tmp/g05_estimador
/tmp/g05_estimador
~~~

O primeiro comando verifica o recetor, incluindo os limites de velocidade, a sequência e a perda de dados. O programa em C++ inclui o mesmo Estimador.h usado no ESP32. Reproduz os CSV de 15, 40 e 120 segundos e testa uma rotação sintética com seis inclinações.

| Registo | Média final | Correções magnéticas |
|---|---:|---:|
| Pitch de 15 s, último segundo | −0,374° | 0 |
| Yaw de 40 s, últimos 5 s | +0,094° | 1000 |
| Yaw de 120 s, últimos 5 s | −5,567° | 0 |

O teste é interrompido se uma verificação falhar. Para comparar os dois programas da placa, executar `cmp testes/imu_ble/Estimador.h testes/imu_resumo/Estimador.h`. Ficheiros iguais não produzem saída.
