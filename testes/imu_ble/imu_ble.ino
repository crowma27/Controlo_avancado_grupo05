#include <BLE.h>
#include <atomic>
static const BLEUUID servico("14ac0500-17a0-4bfc-a341-424150050001");
static const BLEUUID angulos("14ac0500-17a0-4bfc-a341-424150050002");
BLECharacteristic canal;
std::atomic<bool> anunciar(false);
uint16_t sequencia=0;

bool iniciarBLE(){
  if(!BLE.begin("CA05-IMU")) return false;
  BLEServer servidor=BLE.createServer();
  if(!servidor) return false;
  servidor.onDisconnect([](BLEServer, const BLEConnInfo &, uint8_t){anunciar=true;});
  BLEService s=servidor.createService(servico);
  if(!s) return false;
  canal=s.createCharacteristic(angulos,BLEProperty::Read | BLEProperty::Notify,BLEPermission::ReadOpen);
  if(!canal || !servidor.start()) return false;
  BLEAdvertising a=BLE.getAdvertising();
  a.addServiceUUID(servico);
  if(!a.start()) return false;
  Serial.println("BLE CA05-IMU ativo");
  return true;
}

// Formato little endian <BBHIhh. Bits: pronto, mag permitido, aceite, ZARU, erro MPU.
void enviar(uint8_t flags, float pitch, float yaw){
  uint16_t seq=sequencia++;
  if(!canal.getSubscribedCount()) return;
  uint32_t ms=millis();
  uint16_t p=uint16_t(int16_t(lroundf(100*pitch)));
  uint16_t y=uint16_t(int16_t(lroundf(100*yaw)));
  uint8_t b[]={1,flags,uint8_t(seq),uint8_t(seq>>8),
    uint8_t(ms),uint8_t(ms>>8),uint8_t(ms>>16),uint8_t(ms>>24),
    uint8_t(p),uint8_t(p>>8),uint8_t(y),uint8_t(y>>8)};
  canal.setValue(b,sizeof b);
  canal.notify();
}
#include <Wire.h>
#include "Estimador.h"

constexpr uint8_t MPU = 0x68, MAG = 0x0C;
constexpr uint32_t PERIODO_US = 20000; // 50 Hz
uint32_t proximo, anterior, ultimo;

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
  if(!iniciarBLE()){for(;;){Serial.println("Erro BLE");delay(1000);}}
  proximo=micros()+PERIODO_US;
  Serial.println("Manter horizontal e imovel 3 s. R reinicia.");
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

imu::Estimador filtro;
unsigned errosIMU=0,semMag=0,aceites=0,total=0,repousos=0;
bool temAnterior=false;
void reiniciar(){
  filtro=imu::Estimador{};
  temAnterior=false;
  aceites=total=repousos=0;
  Serial.println("Novo zero. Manter horizontal e imovel 3 s.");
}
// Comando final. Estimar os ângulos na placa e notificar o recetor BLE a cada ciclo.
void loop(){
  if(anunciar.exchange(false) && !BLE.startAdvertising()){ anunciar=true; delay(20); }
  while(Serial.available()){
    int cmd=Serial.read();
    if(cmd=='R'||cmd=='r') reiniciar();
  }
  uint32_t agora=micros();
  if(int32_t(agora-proximo)<0){ delay(1);return; }
  proximo+=((agora-proximo)/PERIODO_US+1)*PERIODO_US;
  int16_t v[9]={};
  uint8_t erro=adquirir(v);
  if(erro&14) ++semMag;
  if(erro&1){
    ++errosIMU;
    enviar(16,0,0);
    temAnterior=false;
    if(!filtro.pronto()) filtro=imu::Estimador{};
    if(agora-ultimo>=500000){ultimo=agora; Serial.println("Falha MPU. Verificar cabos e reiniciar com R.");}
    return;
  }
  if(filtro.pronto() && (!temAnterior || agora-anterior>60000)){
    Serial.println("Lacuna IMU. Referencia perdida.");
    reiniciar();
  }
  bool pronto=filtro.pronto();
  filtro.passo(v,!(erro&14),temAnterior?(agora-anterior)*1e-6:0);
  anterior=agora; temAnterior=true;
  if(pronto){
    ++total;
    aceites+=filtro.aceite;
    repousos+=filtro.zaru;
  } else if(filtro.pronto()){
    Serial.printf("PRONTO | norma inicial %.4f | mag %s | bias Z %.4f\n",
      filtro.norma.m,filtro.usarMag?"permitido":"desativado",filtro.yaw.b);
  }
  if(filtro.pronto()) enviar(1 | (filtro.usarMag<<1) | (filtro.aceite<<2) | (filtro.zaru<<3),filtro.pitch.ang,imu::envolver(filtro.yaw.ang));
  else enviar(0,0,0);
  if(agora-ultimo<500000)return;
  ultimo=agora;
  if(!filtro.pronto()){
    Serial.printf("Imovel e horizontal %d/150 | falhas MPU %u MAG %u\n",filtro.n,errosIMU,semMag);
    return;
  }
  Serial.printf("Pitch %.2f | Yaw %.2f | bZ %.4f | Mag %s %u/%u | ZARU %u | falhas MPU %u MAG %u\n",
    filtro.pitch.ang,imu::envolver(filtro.yaw.ang),filtro.yaw.b,
    filtro.usarMag?"ON":"OFF",aceites,total,repousos,errosIMU,semMag);
  aceites=total=repousos=0;
}
