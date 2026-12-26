#include <Wire.h>

constexpr uint8_t MPU = 0x68, MAG = 0x0C;
constexpr uint32_t PERIODO_US = 20000; // 50 Hz
bool ativo = false;
uint32_t proximo, anterior, inicio, indice;

void configurar(uint8_t endereco, uint8_t reg, uint8_t valor) {
  Wire.beginTransmission(endereco);
  Wire.write(reg);
  Wire.write(valor);
  if (Wire.endTransmission() != 0) {
    for (;;) {
      Serial.printf("ERRO I2C endereco=0x%02X reg=0x%02X\n", endereco, reg);
      delay(1000);
    }
  }
}

bool ler(uint8_t endereco, uint8_t reg, uint8_t *dados, uint8_t n) {
  Wire.beginTransmission(endereco);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(endereco,n) != n)
    return false;
  for (int i=0; i<n; ++i) dados[i] = Wire.read();
  return true;
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  if (!Wire.begin(23,22,100000)) {
    for (;;) { Serial.println("ERRO I2C inicializacao"); delay(1000); }
  }
  configurar(MPU,0x6B,0x01);
  delay(100);
  configurar(MPU,0x1C,0x00); // +/-2 g
  configurar(MPU,0x1B,0x00); // +/-250 deg/s
  configurar(MPU,0x6A,0x00);
  configurar(MPU,0x37,0x02); // Bypass
  delay(10);
  configurar(MAG,0x0A,0x00);
  delay(10);
  configurar(MAG,0x0A,0x16); // 16 bit, 100 Hz
  delay(30);
}

// Uma leitura falhada nao apaga os dados validos do outro dispositivo.
// Bits: 1=erro MPU, 2=erro MAG, 4=sem dado novo, 8=overflow MAG.
uint8_t adquirir(int16_t *v) {
  uint8_t imu[14], campo[7], estado, falha = 0;
  if (ler(MPU,0x3B,imu,14)) {
    for (int i=0; i<3; ++i) {
      int j = 2*i;
      v[i] = int16_t((imu[j]<<8) | imu[j+1]);
      v[i+3] = int16_t((imu[j+8]<<8) | imu[j+9]);
    }
  } else falha |= 1;

  if (!ler(MAG,0x02,&estado,1)) falha |= 2;
  else if (!(estado & 1)) falha |= 4;
  else if (!ler(MAG,0x03,campo,7)) falha |= 2;
  else if (campo[6] & 8) falha |= 8;
  else {
    for (int i=0; i<3; ++i)
      v[i+6] = int16_t((campo[2*i+1]<<8) | campo[2*i]);
  }
  return falha;
}

// Aquisição por USB. Enviar os valores brutos e os tempos para repetir os cálculos no MATLAB.
void loop() {
  while (Serial.available()) {
    int c = Serial.read();
    if (c == 'P') ativo = false;
    if (c == 'S') {
      Serial.println("IMU50");
      indice = 0;
      proximo = micros() + PERIODO_US;
      ativo = true;
    }
  }
  uint32_t agora = micros();
  if (!ativo || int32_t(agora-proximo) < 0) { delay(1); return; }
  uint32_t saltos = (agora-proximo)/PERIODO_US;
  proximo += (saltos+1)*PERIODO_US;
  if (!indice) inicio = agora;
  uint32_t dt = indice ? agora-anterior : 0;
  anterior = agora;
  indice += saltos;
  int16_t v[9] = {};
  uint8_t falha = adquirir(v);
  // k,t_us,dt_us,estado,Ax,Ay,Az,Gx,Gy,Gz,Mx,My,Mz (RAW nativo)
  Serial.printf("%lu,%lu,%lu,%u,%d,%d,%d,%d,%d,%d,%d,%d,%d\n",
    (unsigned long)indice, (unsigned long)(agora-inicio), (unsigned long)dt,
    falha,v[0],v[1],v[2],v[3],v[4],v[5],v[6],v[7],v[8]);
  ++indice;
}
