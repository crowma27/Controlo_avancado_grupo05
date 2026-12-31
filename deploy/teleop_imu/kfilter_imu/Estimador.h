#pragma once
#include <stdint.h>
#include <math.h>

namespace imu {
constexpr double graus=57.29577951308232;
inline double envolver(double x){return x-360*floor((x+180)/360);}
// Calcular média e variância sem guardar todas as amostras na memória da placa.
struct Media {
  int n=0;
  double m=0,s=0;
  void add(double x){double d=x-m; m+=d/(++n); s+=d*(x-m);}
  double var()const{return n>1?s/(n-1):0;}
};
// Covariancia simetrica [a c; c d] para angulo e desvio angular.
struct Filtro {
  double ang=0,b=0,a=0,c=0,d=0,R=0,V=0;
  void iniciar(double r,const Media& g){
    R=fmax(r,1e-8); V=fmax(g.var(),1e-8); b=g.m; a=R; d=V/g.n;
  }
  void prever(double w,double h){
    // Integrar a velocidade corrigida pelo desvio durante h segundos e propagar a incerteza.
    ang+=h*(w-b);
    a+=h*(h*d-2*c)+h*h*V;
    c-=h*d; d+=0.0001*h;
  }
  void corrigir(double e,bool ajustarBias){
    double S=a+R, k=a/S;
    ang+=k*e;
    // Só o pitch permite que a referência angular altere o desvio. No yaw essa tarefa cabe ao repouso.
    if(ajustarBias){b+=c*e/S; d-=c*c/S;}
    a*=R/S; c*=R/S;
  }
  void repouso(double w){
    // Com a placa parada, a média de 25 leituras de Gz mede o desvio com menor variância.
    double r=V/25;
    b+=d/(d+r)*(w-b);
    c*=r/(d+r); d*=r/(d+r);
  }
};
struct Estimador {
  Filtro pitch,yaw;
  Media gx,gy,gz,gyTotal,theta,mag,norma;
  int n=0,bloco=0;
  bool parado=true,usarMag=false,aceite=false,zaru=false;
  double soma=0,prevY=0,prevZ=0,primeiro=0,rho=0;
  double integral=0,tempo=0,somaI=0,somaT=0;
  bool pronto()const{return n==150;}
  // Exige repouso no arranque. Uma falha do MAG nao bloqueia os inerciais.
  void passo(const int16_t *v,bool campo,double h){
    double x=v[0]/16384.,y=v[1]/16384.,z=v[2]/16384.;
    double wx=v[3]/131.,wy=v[4]/131.,wz=v[5]/131.;
    double normaA=sqrt(x*x+y*y+z*z);
    // Corrigir o zero e a escala de cada eixo antes de calcular a inclinação pela gravidade.
    double p=graus*atan2(-(x-.022337)/.995445,
                         hypot((y-.011383)/1.001496,(z+.006104)/1.010991));
    // Mx alinhado = My nativo e My alinhado = Mx nativo.
    double mx=v[7]-6.355,my=v[6]+73.0316666667;
    const double a=37.0833333333,b=-44.0833333333,c=42.86,d=34.1866666667;
    // Aplicar a inversa da matriz obtida nas quatro orientações horizontais.
    double u=(mx*d-my*c)/(a*d-b*c),q=(my*a-mx*b)/(a*d-b*c);
    rho=campo?hypot(u,q):0;
    double az=graus*atan2(q,u);
    bool nivel=z>0 && hypot(x,y)<.17;
    aceite=zaru=false;
    if(!pronto()){
      if(!nivel || fabs(normaA-1)>.05 || fabs(wx)>6 || fabs(wy)>6 || fabs(wz)>3){
        *this=Estimador{}; return;
      }
      gx.add(wx); gz.add(wz); gyTotal.add(wy);
      if(n){tempo+=h; integral+=h*(prevZ+wz)/2;}
      somaT+=tempo; somaI+=integral;
      if(campo && rho>0){
        if(!mag.n) primeiro=az;
        mag.add(primeiro+envolver(az-primeiro)); norma.add(rho);
      }
      if(n<100){gy.add(wy);theta.add(p);}
      if(n==99)pitch.iniciar(theta.var(),gy);
      if(++n==150){
        if(gx.var()>.36 || gyTotal.var()>.36 || gz.var()>.36){*this=Estimador{};return;}
        // A referência inicial exige 150 leituras válidas e intensidade média próxima da calibração.
        usarMag=mag.n==150 && fabs(norma.m-1)<=.260726854 && mag.var()>0;
        yaw.iniciar(mag.var(),gz);
        yaw.ang=integral-somaI/n-gz.m*(tempo-somaT/n);
      }
    } else {
      yaw.prever((prevZ+wz)/2,h);
      soma+=wz;
      parado=parado && fabs(wx-gx.m)<1 && fabs(wy-gyTotal.m)<1 &&
             fabs(wz-gz.m)<1 && fabs(normaA-1)<.04;
      // Só atualizar o desvio se todas as 25 amostras indicarem repouso. Manter o rumo acumulado.
      if(++bloco==25){
        if(parado){yaw.repouso(soma/25);zaru=true;}
        bloco=0;soma=0;parado=true;
      }
      if(usarMag && campo && nivel && fabs(rho-1)<=.260726854){
        double e=envolver(az-mag.m-yaw.ang);
        // Rejeitar diferenças superiores a três desvios padrão da inovação e conservar a previsão.
        if(e*e<=9*(yaw.a+yaw.R)){yaw.corrigir(e,false);aceite=true;}
      }
    }
    if(n>100){pitch.prever(prevY,h);pitch.corrigir(p-theta.m-pitch.ang,true);}
    prevY=wy;prevZ=wz;
  }
};
}
