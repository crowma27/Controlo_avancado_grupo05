// Compilar na raiz do repositorio com g++ -std=c++17 verificacao/teste_estimador.cpp
#include "../testes/imu_ble/Estimador.h"
#include <algorithm>
#include <cassert>
#include <fstream>
#include <iostream>
#include <sstream>
#include <vector>

// Gerar uma inclinacao em Y seguida de uma rotacao de 30 graus em torno
// da vertical do mundo. Sem campo magnetico, roll nulo e sem ruido.
void combinado(double pitch) {
    imu::Estimador f;
    int16_t v[9]={0,0,16384,0,0,0,0,0,0};
    for(int i=0;i<150;++i) f.passo(v,false,.02);
    assert(f.pronto());
    for(int i=1;i<=50;++i){
        double t=pitch*i/(50*imu::graus);
        v[0]=lround(-16384*sin(t)); v[2]=lround(16384*cos(t));
        v[4]=lround(131*pitch);
        f.passo(v,false,.02);
    }
    double t=pitch/imu::graus;
    v[4]=0; v[3]=lround(-131*30*sin(t)); v[5]=lround(131*30*cos(t));
    for(int i=0;i<50;++i) f.passo(v,false,.02);
    v[3]=v[5]=0; f.passo(v,false,.02);
    std::cout<<"Pitch "<<pitch<<" | yaw estimado "<<f.yaw.ang<<" graus\n";
    assert(fabs(f.yaw.ang-30*cos(t))<.01);
}

void reproduzir(const char *id,int n,bool pitch,double alvo,int correcoes){
    std::ifstream in(std::string("matlab/dados/imu_")+id+".csv");
    std::string linha;
    if(!std::getline(in,linha)) throw std::runtime_error("Abrir a partir da raiz do projeto.");
    imu::Estimador f;
    int k,t,h,e,aceites=0;
    std::vector<double> y;
    while(std::getline(in,linha)){
        std::replace(linha.begin(),linha.end(),',',' ');
        std::istringstream s(linha);
        int16_t v[9];
        s>>k>>t>>h>>e;
        for(auto &a:v) s>>a;
        assert(s && k==int(y.size()) && !(e&1));
        f.passo(v,!(e&14),h*1e-6);
        aceites+=f.aceite;
        y.push_back(pitch?f.pitch.ang:f.yaw.ang);
    }
    assert(int(y.size())==n && f.pronto());
    int janela=pitch?50:250;
    double media=0;
    for(int i=n-janela;i<n;++i) media+=y[i]/janela;
    std::cout<<id<<" | media final "<<media<<" | correcoes "<<aceites<<std::endl;
    assert(fabs(media-alvo)<.002 && aceites==correcoes);
}

int main(){
    assert(imu::envolver(179-(-179))==-2 && imu::envolver(-179-179)==2);
    for(double p:{0.,15.,25.,30.,45.,60.}) combinado(p);
    reproduzir("20261224_125133_414",750,true,-.374,0);
    reproduzir("20261225_131154_379",2000,false,.094,1000);
    reproduzir("20261225_140639_977",6000,false,-5.567,0);
}
