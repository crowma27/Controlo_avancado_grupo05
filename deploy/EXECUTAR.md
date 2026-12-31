# Python e MuJoCo • Executar o jogo

Usar um terminal na raiz do projeto, um nível acima de deploy. O ambiente da disciplina usa Python 3.8. Se o ambiente virtual já estiver instalado, ativá-lo e avançar diretamente para os testes.

## Instalação num ambiente novo em Linux

~~~bash
python3.8 -m venv .venv
source .venv/bin/activate
python -m pip install -e ./deploy
python -m pip install -r deploy/requirements-ble.txt
~~~

## Testar sem placa

~~~bash
python deploy/deploy_mujoco/teleop_imu_mjc_game.py g1.yaml --demo
~~~

O modo de demonstração gera gestos artificiais e permite verificar a simulação sem Bluetooth.

## Conduzir com a placa

Ativar o Bluetooth e carregar [kfilter_imu.ino](teleop_imu/kfilter_imu/kfilter_imu.ino). Deixar a placa horizontal e imóvel durante a calibração.

~~~bash
python deploy/deploy_mujoco/teleop_imu_mjc_game.py g1.yaml
~~~

Aguardar a ligação a CA05-IMU. Inclinar no sentido de pitch positivo para avançar e no sentido contrário para recuar. A velocidade máxima de avanço é atingida a 30°. Para fazer curvas, começar com uma inclinação entre 15° e 25°. Rodar a placa em torno de Z e voltar à direção inicial para parar de virar. Nivelar a placa para parar o avanço.

O comando atua sobre a velocidade de rotação. A seta verde antecipa a orientação após um segundo e a azul indica a atual. Atravessar ±180° pode inverter a velocidade pedida. A rotação já atinge o limite aos 45°.

## Diagnóstico

Para ver os pacotes sem o jogo, executar `python deploy/deploy_mujoco/imu_ble.py`. Fechar com Ctrl+C antes de abrir o simulador. Ambos os programas aceitam --address, --invert-pitch e --invert-yaw. As inversões alteram o sinal do respetivo eixo.

- CALIBRAR indica que a placa ainda não concluiu o arranque.
- SEM DADOS indica falta de dados válidos. Ao fim de 300 ms sem atualização, os pedidos de velocidade passam a zero.
- MAG ON permite correções magnéticas quando as condições são válidas. MAG OFF mantém a estimação inercial.
