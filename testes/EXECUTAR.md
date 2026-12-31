# ESP32-C6 • Programa a carregar

No Arduino IDE, selecionar **ESP32C6 Dev Module**, núcleo ESP32 4.0.0, **USB CDC On Boot** ativo e a porta da placa. A ligação I²C usa SDA no GPIO 23 e SCL no GPIO 22. Usar 115200 baud no monitor série.

| Tarefa | Abrir no Arduino IDE |
|---|---|
| Recolher dados para o MATLAB | [imu_matlab/imu_matlab.ino](imu_matlab/imu_matlab.ino) |
| Medir os gestos em bancada | [imu_resumo/imu_resumo.ino](imu_resumo/imu_resumo.ino) |
| Jogar no MuJoCo com Bluetooth | [imu_ble/imu_ble.ino](imu_ble/imu_ble.ino) |

Carregar apenas o programa correspondente à tarefa. Cada carregamento substitui o anterior. Manter Estimador.h junto de cada sketch que o utiliza. O firmware final [kfilter_imu.ino](../deploy/teleop_imu/kfilter_imu/kfilter_imu.ino) é idêntico ao imu_ble.ino usado nos ensaios e referido no relatório. As três cópias de Estimador.h devem permanecer iguais.

## Aquisição por USB

Fechar o monitor série antes de abrir a porta no MATLAB. Seguir [o guia MATLAB](../matlab/EXECUTAR.md). O programa aguarda o comando de início enviado pela função adquirirIMU.

## Ensaio de bancada

Deixar a placa nivelada e imóvel no arranque. No monitor série, enviar T, aguardar PODES MOVER, executar o gesto e regressar à marca. Depois de imobilizar a placa, enviar F e aguardar dois segundos. Guardar o resumo. Repetir para inclinação, rotação e movimento combinado. V mostra valores em direto e R redefine o zero.

## Comando Bluetooth

Carregar imu_ble.ino. Apontar a marca para a frente com Z para cima e manter a placa imóvel até aparecer PRONTO. R permite calibrar de novo. MAG OFF indica que a referência magnética ficou desativada. O giroscópio continua a funcionar e o desvio pode ser atualizado em repouso. Consultar [o guia do simulador](../deploy/EXECUTAR.md).
