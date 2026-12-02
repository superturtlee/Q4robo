#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
using byte = uint8_t;
class String: public std::string {
public:
  using std::string::string;
  String()=default;
  String(const std::string &s):std::string(s){}
  long toInt() const{return std::strtol(c_str(),nullptr,10);}
  float toFloat() const{return std::strtof(c_str(),nullptr);}
  bool startsWith(const String &s) const{return rfind(s,0)==0;}
  bool equals(const String &s) const{return *this==s;}
  char charAt(unsigned int n) const{return n<size()?at(n):0;}
  int indexOf(char c) const{auto p=find(c);return p==npos?-1:static_cast<int>(p);}
  String substring(unsigned int from,unsigned int to=UINT32_MAX) const{
    from=std::min(from,static_cast<unsigned int>(size()));to=std::min(to,static_cast<unsigned int>(size()));
    if(from>to)std::swap(from,to);return substr(from,to-from);
  }
  void trim(){auto start=find_first_not_of(" \r\n\t");if(start==npos){clear();return;}auto end=find_last_not_of(" \r\n\t");*this=substr(start,end-start+1);}
};
using std::min;
using std::max;
constexpr double PI=3.14159265358979323846;
constexpr double TWO_PI=2*PI;
constexpr int INPUT=0, OUTPUT=1, INPUT_PULLUP=2, HIGH=1, LOW=0;
inline double radians(double d){return d*PI/180;}
inline double degrees(double r){return r*180/PI;}
template<class T> T constrain(T v,T a,T b){return std::clamp(v,a,b);}
inline long map(long x,long a,long b,long c,long d){return (x-a)*(d-c)/(b-a)+c;}
inline double sim_rpc(const std::string &line){
  std::cout<<line<<std::endl;
  double answer;
  if(!(std::cin>>answer))std::exit(0);
  return answer;
}
inline void delay(unsigned long ms){sim_rpc("D "+std::to_string(ms));}
inline void delayMicroseconds(unsigned int us){sim_rpc("U "+std::to_string(us));}
inline unsigned long millis(){return static_cast<unsigned long>(sim_rpc("T"));}
inline unsigned long micros(){return static_cast<unsigned long>(sim_rpc("T")*1000);}
inline void yield(){delay(1);}
inline void pinMode(int,int){}
inline int digitalRead(int pin){return static_cast<int>(sim_rpc("I "+std::to_string(pin)));}
inline int analogRead(int pin){return static_cast<int>(sim_rpc("A "+std::to_string(pin)));}
inline void digitalWrite(int pin,int value){sim_rpc("O "+std::to_string(pin)+" "+std::to_string(value));}
inline long random(long n){return n?std::rand()%n:0;}
inline long random(long a,long b){return a+random(b-a);}
inline void randomSeed(unsigned int s){std::srand(s);}
struct SimSerial {
  unsigned long timeout=1000;
  void begin(unsigned long){}
  explicit operator bool()const{return true;}
  void flush(){std::cerr.flush();}
  int available(){return static_cast<int>(sim_rpc("V"));}
  int read(){return static_cast<int>(sim_rpc("R"));}
  int peek(){return static_cast<int>(sim_rpc("P"));}
  void setTimeout(unsigned long ms){timeout=ms;}
  int timedRead(){unsigned long start=millis();do{int c=read();if(c>=0)return c;delay(1);}while(millis()-start<timeout);return -1;}
  int timedPeek(){unsigned long start=millis();do{int c=peek();if(c>=0)return c;delay(1);}while(millis()-start<timeout);return -1;}
  String readStringUntil(char terminator){String s;int c;while((c=timedRead())>=0&&c!=terminator)s+=static_cast<char>(c);return s;}
  String readString(){String s;int c;while((c=timedRead())>=0)s+=static_cast<char>(c);return s;}
  size_t readBytes(char *buffer,size_t length){size_t i=0;for(;i<length;i++){int c=timedRead();if(c<0)break;buffer[i]=static_cast<char>(c);}return i;}
  size_t readBytesUntil(char terminator,char *buffer,size_t length){size_t i=0;for(;i<length;i++){int c=timedRead();if(c<0||c==terminator)break;buffer[i]=static_cast<char>(c);}return i;}
  double parseNumber(bool floating){
    String s;int c;
    while((c=timedPeek())>=0&&!(c=='-'||c=='+'||(c>='0'&&c<='9')||(floating&&c=='.')))read();
    if(c<0)return 0;
    if(c=='-'||c=='+')s+=static_cast<char>(read());
    bool dot=false;
    while((c=timedPeek())>=0){if(c>='0'&&c<='9')s+=static_cast<char>(read());else if(floating&&c=='.'&&!dot){dot=true;s+=static_cast<char>(read());}else break;}
    return std::strtod(s.c_str(),nullptr);
  }
  long parseInt(){return static_cast<long>(parseNumber(false));}
  float parseFloat(){return static_cast<float>(parseNumber(true));}
  size_t write(uint8_t c){std::cerr<<static_cast<char>(c);return 1;}
  size_t write(const char *s){std::cerr<<s;return std::char_traits<char>::length(s);}
  template<class T> void print(const T &v){std::cerr<<v;}
  void print(double v,int precision){std::cerr<<std::fixed<<std::setprecision(precision)<<v<<std::defaultfloat;}
  template<class T> void println(const T &v){print(v);std::cerr<<'\n';}
  void println(double v,int precision){print(v,precision);std::cerr<<'\n';}
  void println(){std::cerr<<'\n';}
} inline Serial;
