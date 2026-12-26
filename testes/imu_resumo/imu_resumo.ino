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
// T e F delimitam um movimento livre. O calculo continua com o monitor em pausa.
enum Fase { LIVRE, INICIAL, MOVIMENTO, FINAL, PAUSA };
Fase fase=LIVRE;
struct Ensaio {
  double p0=0,y0=0,p1=0,y1=0,pMin=0,pMax=0,yMin=0,yMax=0;
  double picoZ=0,magDelta=0,picoInicio=0,picoFim=0;
  unsigned n=0,numMag=0,amostras=0,semCampo=0;
  uint32_t inicio=0;
} teste;

void comandoTeste(int cmd){
  if(cmd=='V'||cmd=='v'){fase=LIVRE;return;}
  if(cmd=='T'||cmd=='t'){
    if(!filtro.pronto()){Serial.println("Aguarda PRONTO.");return;}
    teste=Ensaio{}; fase=INICIAL;
    Serial.println("Inicio: fica parado 2 s ate aparecer PODES MOVER.");
  }
  if((cmd=='F'||cmd=='f') && fase==MOVIMENTO){
    fase=FINAL;teste.n=0;
    Serial.println("Fim: fica parado 2 s.");
  }
}
void registar(uint32_t agora,double gz,double movimento,double corMag,bool falta){
  if(fase==LIVRE||fase==PAUSA)return;
  double p=filtro.pitch.ang,y=filtro.yaw.ang;
  double vel=fabs(gz-filtro.yaw.b);
  if((fase==INICIAL||fase==FINAL) && movimento>3){
    if(teste.n) Serial.println("Movimento. Aguarda 2 s em repouso.");
    teste.n=0;
    if(fase==INICIAL){teste=Ensaio{};return;}
    teste.p1=teste.y1=teste.picoFim=0;
    teste.pMin=fmin(teste.pMin,p);teste.pMax=fmax(teste.pMax,p);
    teste.yMin=fmin(teste.yMin,y);teste.yMax=fmax(teste.yMax,y);
    teste.picoZ=fmax(teste.picoZ,vel);teste.magDelta+=corMag;
    teste.numMag+=filtro.aceite;++teste.amostras;teste.semCampo+=falta;
    return;
  }
  if(fase==INICIAL){
    teste.p0+=p;teste.y0+=y;
    teste.picoInicio=fmax(teste.picoInicio,vel);
    if(++teste.n==100){
      teste.p0/=100;teste.y0/=100;
      teste.pMin=teste.pMax=teste.p0;
      teste.yMin=teste.yMax=teste.y0;
      teste.inicio=agora;fase=MOVIMENTO;
      Serial.println("PODES MOVER. Volta a marca, para e envia F.");
    }
    return;
  }
  teste.pMin=fmin(teste.pMin,p);teste.pMax=fmax(teste.pMax,p);
  teste.yMin=fmin(teste.yMin,y);teste.yMax=fmax(teste.yMax,y);
  teste.picoZ=fmax(teste.picoZ,vel);
  teste.magDelta+=corMag;teste.numMag+=filtro.aceite;
  ++teste.amostras;teste.semCampo+=falta;
  if(fase!=FINAL)return;
  teste.p1+=p;teste.y1+=y;
  teste.picoFim=fmax(teste.picoFim,vel);
  if(++teste.n<100)return;
  fase=PAUSA;
  Serial.printf("RESUMO %.1f s | min / max / regresso relativos em graus\n",(agora-teste.inicio)*1e-6);
  Serial.printf("Pitch %+.2f / %+.2f / %+.2f\n",teste.pMin-teste.p0,teste.pMax-teste.p0,teste.p1/100-teste.p0);
  Serial.printf("Yaw   %+.2f / %+.2f / %+.2f\n",teste.yMin-teste.y0,teste.yMax-teste.y0,teste.y1/100-teste.y0);
  Serial.printf("Pico |Gz-bZ| %.2f graus/s | inicio %.2f fim %.2f\n",teste.picoZ,teste.picoInicio,teste.picoFim);
  Serial.printf("Mag %s %u/%u | soma correcoes %+.2f graus | falhas MAG %u\n",
    filtro.usarMag?"ON":"OFF",teste.numMag,teste.amostras,teste.magDelta,teste.semCampo);
  Serial.println("T novo teste | V valores em direto | R novo zero");
}

void reiniciar(){
  fase=LIVRE;
  filtro=imu::Estimador{};
  temAnterior=false;
  aceites=total=repousos=0;
  Serial.println("Novo zero. Manter horizontal e imovel 3 s.");
}
// Diagnóstico sem jogo. Usar T e F para medir os extremos e o regresso de um gesto.
void loop(){
  while(Serial.available()){
    int cmd=Serial.read();
    comandoTeste(cmd);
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
  double h=temAnterior?(agora-anterior)*1e-6:0;
  double prev=filtro.yaw.ang+h*((filtro.prevZ+v[5]/131.)/2-filtro.yaw.b);
  filtro.passo(v,!(erro&14),temAnterior?(agora-anterior)*1e-6:0);
  anterior=agora; temAnterior=true;
  if(pronto){
    double movimento=fmax(fabs(v[3]/131.-filtro.gx.m),fmax(fabs(v[4]/131.-filtro.pitch.b),fabs(v[5]/131.-filtro.yaw.b)));
    registar(agora,v[5]/131.,movimento,filtro.aceite?filtro.yaw.ang-prev:0,erro&14);
    ++total;
    aceites+=filtro.aceite;
    repousos+=filtro.zaru;
  } else if(filtro.pronto()){
    Serial.printf("PRONTO | norma inicial %.4f | mag %s | bias Z %.4f\n",
      filtro.norma.m,filtro.usarMag?"permitido":"desativado",filtro.yaw.b);
  }
  if(agora-ultimo<500000)return;
  ultimo=agora;
  if(!filtro.pronto()){
    Serial.printf("Imovel e horizontal %d/150 | falhas MPU %u MAG %u\n",filtro.n,errosIMU,semMag);
    return;
  }
  if(fase!=LIVRE){aceites=total=repousos=0;return;}
  Serial.printf("Pitch %.2f | Yaw %.2f | bZ %.4f | Mag %s %u/%u | ZARU %u | falhas MPU %u MAG %u\n",
    filtro.pitch.ang,imu::envolver(filtro.yaw.ang),filtro.yaw.b,
    filtro.usarMag?"ON":"OFF",aceites,total,repousos,errosIMU,semMag);
  aceites=total=repousos=0;
}
