#include <at89x52.h>
#include <mcs51/compiler.h>
#define MPU_SDA P0_5
#define MPU_SCL P0_6
#define MPU_AD0 P0_7
#define STOP_LEFT 1410U
#define STOP_RIGHT 1377U

static __data unsigned char sensor_addr=0x68;
/* Left/right Timer0 ticks, then test/observation counts of 20 ms frames. */
static __idata unsigned int cfg[4][4]={
 {STOP_LEFT,STOP_RIGHT,0,50}, {1505,1270,150,50},
 {1328,1324,50,50}, {1448,1459,50,50}
};
static __data unsigned int active_l=STOP_LEFT,active_r=STOP_RIGHT,remaining,observation;
static __data unsigned char mode,last_mode,stage,used,sent,count,overflow;
static __idata char out[48],input[24];

/* Candidates halfway from neutral to the corresponding timed turn. */
static __idata unsigned int slow[2][2]={{1369,1351},{1429,1418}};
static __idata unsigned char degrees[2]={90,90},slow_deg=15,tol10=10,hold=10;
static __idata unsigned int rate_limit=500,timeout=300;
static __data signed char yaw_sign=1;
static __data unsigned char sign_confirmed,held,reason,sensor,cal_count,delay_frames;
static __idata long budget,yaw,fraction;
static __idata int raw,bias,lo,hi;
static __idata unsigned int stamp;
static unsigned int timer_read(void) {
 unsigned char a,b,l;do{a=TH2;l=TL2;b=TH2;}while(a!=b);return ((unsigned int)a<<8)|l;
}
unsigned char __sdcc_external_startup(void) __nonbanked __naked {
 /* The fan driver is off with A=P2.6 and B=P2.7 both low. */
 __asm
 clr _P2_7
 clr _P2_6
 clr _P0_2
 clr _P1_4
 mov dpl,#0
 ret
 __endasm;
}
/* Timer is loaded before rising edge. Timer count is not measured pin width.
 * Identical instruction sequence for both wheels. UART never runs in pulse. */
static void pulse_l(unsigned int reload) __naked {
 reload;
 __asm
 clr _TR0
 clr _TF0
 mov _TH0,dph
 mov _TL0,dpl
 setb _P0_2
 setb _TR0
 00001$:
 jnb _TF0,00001$
 clr _P0_2
 clr _TR0
 ret
 __endasm;
}
static void pulse_r(unsigned int reload) __naked {
 reload;
 __asm
 clr _TR0
 clr _TF0
 mov _TH0,dph
 mov _TL0,dpl
 setb _P1_4
 setb _TR0
 00002$:
 jnb _TF0,00002$
 clr _P1_4
 clr _TR0
 ret
 __endasm;
}

static void i2c_delay(void)
{
    NOP(); NOP(); NOP(); NOP(); NOP();
}

static void i2c_start(void)
{
    MPU_SDA = 1;
    MPU_SCL = 1;
    i2c_delay();
    MPU_SDA = 0;
    i2c_delay();
    MPU_SCL = 0;
    i2c_delay();
}

static void i2c_stop(void)
{
    MPU_SDA = 0;
    i2c_delay();
    MPU_SCL = 1;
    i2c_delay();
    MPU_SDA = 1;
    i2c_delay();
}

/* Return 0 when the slave ACKs, 1 on NACK. */
static unsigned char i2c_write_byte(unsigned char value)
{
    unsigned char i;
    unsigned char ack;

    for (i = 0; i < 8U; i++) {
        MPU_SDA = (value & 0x80U) ? 1 : 0;
        i2c_delay();
        MPU_SCL = 1;
        i2c_delay();
        MPU_SCL = 0;
        i2c_delay();
        value <<= 1;
    }

    MPU_SDA = 1;          /* release SDA and read ACK */
    i2c_delay();
    MPU_SCL = 1;
    i2c_delay();
    ack = (unsigned char)MPU_SDA;
    MPU_SCL = 0;
    i2c_delay();
    return ack;
}

/* ack=1: master sends ACK for another byte; ack=0: NACK for the last byte. */
static unsigned char i2c_read_byte(unsigned char ack)
{
    unsigned char i;
    unsigned char value = 0;

    MPU_SDA = 1;
    for (i = 0; i < 8U; i++) {
        value <<= 1;
        MPU_SCL = 1;
        i2c_delay();
        value |= (unsigned char)MPU_SDA;
        MPU_SCL = 0;
        i2c_delay();
    }

    MPU_SDA = ack ? 0 : 1;
    i2c_delay();
    MPU_SCL = 1;
    i2c_delay();
    MPU_SCL = 0;
    i2c_delay();
    MPU_SDA = 1;
    return value;
}

static unsigned char mpu_write_reg(unsigned char reg, unsigned char value)
{
    unsigned char bad = 0;

    i2c_start();
    bad |= i2c_write_byte((unsigned char)(sensor_addr << 1));
    bad |= i2c_write_byte(reg);
    bad |= i2c_write_byte(value);
    i2c_stop();
    return bad;
}

static unsigned char mpu_read_regs(unsigned char reg, unsigned char *buf, unsigned char len)
{
    unsigned char i;
    unsigned char bad = 0;

    i2c_start();
    bad |= i2c_write_byte((unsigned char)(sensor_addr << 1));
    bad |= i2c_write_byte(reg);
    i2c_start();
    bad |= i2c_write_byte((unsigned char)((sensor_addr << 1) | 1U));

    for (i = 0; i < len; i++) {
        buf[i] = i2c_read_byte((unsigned char)(i + 1U < len));
    }

    i2c_stop();
    return bad;
}
static unsigned char read_raw(void) {
 unsigned char b[2];if(mpu_read_regs(0x47,b,2))return 0;
 raw=(int)(((unsigned int)b[0]<<8)|b[1]);return 1;
}
static unsigned char begin_sensor(void) {
 unsigned char who;sensor_addr=0x68;
 if(mpu_read_regs(0x75,&who,1)||who!=0x68){sensor_addr=0x69;if(mpu_read_regs(0x75,&who,1)||who!=0x68)return 0;}
 if(mpu_write_reg(0x6b,0x80))return 0;
 sensor=1;delay_frames=6;cal_count=0;budget=0;lo=32767;hi=-32767;return 1;
}
static void stop(void) {
 if(mode==7)sensor=0;
 remaining=0;active_l=cfg[0][0];active_r=cfg[0][1];observation=cfg[last_mode][3];mode=observation?4:0;
}
static void fault(unsigned char why){reason=why;stop();}
static void end_frame(void) {
 if(mode>=5)return;
 if(remaining){remaining--;if(!remaining)stop();}else if(observation){observation--;if(!observation)mode=0;}
}
static void sample(void) {
 unsigned int now,dt;long n,delta,e,progress;int rate;
 if(!sensor||sensor==4)return;
 if(sensor==1){if(--delay_frames)return;
  if(mpu_write_reg(0x6b,0)||mpu_write_reg(0x1b,0)||mpu_write_reg(0x1a,0)){sensor=4;mode=0;reason=2;return;}
  sensor=2;return;
 }
 now=timer_read();dt=now-stamp;stamp=now;
 if(!read_raw()){sensor=4;if(mode==5||mode==6)fault(2);else if(mode==7){mode=0;reason=2;}return;}
 if(sensor==2){
  budget+=raw;if(raw<lo)lo=raw;if(raw>hi)hi=raw;
  if(++cal_count==64){bias=(int)(budget/64L);if((long)hi-lo>150L||bias>2000||bias< -2000){sensor=4;reason=3;mode=0;return;}yaw=fraction=0;sensor=3;mode=0;reason=0;}return;
 }
 if(dt>30000U||dt<1000U||raw>30000||raw< -30000){sensor=4;if(mode==5||mode==6)fault(4);return;}
 rate=(int)(((long)raw-bias)*yaw_sign);
 n=(long)rate*dt+fraction;delta=n/120730L;fraction=n-delta*120730L;yaw+=delta;
 if(yaw>180000L)yaw-=360000L;if(yaw< -180000L)yaw+=360000L;
 if(mode!=5&&mode!=6)return;
 if(budget<=(long)dt){fault(5);return;}budget-=dt;
 progress=mode==5?yaw:-yaw;if(progress< -5000L){fault(6);return;}
 e=(long)degrees[mode-5]*1000L-progress;
 if(e< -(long)tol10*100L){fault(7);return;}
 if(e<=(long)tol10*100L){active_l=cfg[0][0];active_r=cfg[0][1];
  if(rate<=(int)rate_limit&&rate>=-(int)rate_limit){if(++held>=hold){reason=1;stop();}}else held=0;
 }else{held=0;if(e<=(long)slow_deg*1000L){active_l=slow[mode-5][0];active_r=slow[mode-5][1];}else{active_l=cfg[last_mode][0];active_r=cfg[last_mode][1];}}
}
static void put(char c){out[used++]=c;}
static void str(const __code char *p){while(*p)put(*p++);}
static void num(unsigned int n){unsigned char d=0;
 while(n>=1000){n-=1000;d++;}put('0'+d);d=0;
 while(n>=100){n-=100;d++;}put('0'+d);d=0;
 while(n>=10){n-=10;d++;}put('0'+d);put('0'+n);
}
static void signed_num(long n){unsigned char d=0;if(n<0){put('-');n=-n;}else put('+');while(n>=10000L){n-=10000L;d++;}if(d)put('0'+d);num((unsigned int)n);}
static void reply(const __code char *p){stage=0;used=sent=0;str("\r\n");str(p);str("\r\n");}
static void snapshot(void){stage=1;used=sent=0;}
static void chunk(void){unsigned char i;used=sent=0;
 if(stage==1)str("CAL3 DAGE hz=11059200 tick=625/576us frame=20ms\n");
 else if(stage>=2&&stage<=5){i=stage-2;put("SFLR"[i]);put(',');num(cfg[i][0]);put(',');num(cfg[i][1]);put(',');num(cfg[i][2]);put(',');num(cfg[i][3]);str("\r\n");}
 else if(stage==6||stage==7){i=stage-6;put('A'+i);put(',');num(slow[i][0]);put(',');num(slow[i][1]);put(',');num(degrees[i]);str("\r\n");}
 else if(stage==8){str("P,");num(slow_deg);put(',');num(tol10);put(',');num(rate_limit);put(',');num(hold);str("\r\n");}
 else if(stage==9){str("T,");num(timeout);put(',');signed_num(yaw_sign);put(',');num(sign_confirmed);str("\r\n");}
 else if(stage==10){str("LIVE,");num(mode);put(',');num(active_l);put(',');num(active_r);put(',');num(remaining);put(',');num(observation);str("\r\n");}
 else if(stage==11){str("MPU,");num(sensor);put(',');signed_num(yaw/10L);put(',');signed_num(raw);put(',');signed_num(bias);put(',');num(reason);str("\r\n");}
 else{str("END\r\n");stage=0;return;}stage++;
}
/* Reject a reversed or faster "slow" pulse after any neutral/turn edits. */
static unsigned char angle_pulses_valid(unsigned char turn) {
 unsigned char wheel;
 for(wheel=0;wheel<2;wheel++) {
  unsigned int fast=cfg[turn+2][wheel];
  unsigned int candidate=slow[turn][wheel];
  unsigned int neutral=cfg[0][wheel];
  if(turn==0 ? !(fast<=candidate && candidate<neutral)
             : !(neutral<candidate && candidate<=fast))return 0;
 }
 return 1;
}
static void command(void){unsigned char i,field=0,digits=0,idx,start;unsigned int v[4],n=0;
 if(remaining||observation||mode>=5){reply("BUSY");return;}
 if(count==1&&input[0]=='I'){
  active_l=cfg[0][0];active_r=cfg[0][1];sensor=0;reason=0;
  if(begin_sensor()){mode=7;reply("OK");}else{sensor=4;reason=2;reply("MPUERR");}return;
 }
 if(count==2&&input[0]=='G'&&input[1]>='1'&&input[1]<='5'){
  idx=input[1]-'0';reason=0;
  if(idx>=4){if(sensor!=3||!sign_confirmed){reply("MPUERR");return;}
   if(!angle_pulses_valid(idx-4)){reply("TURNERR");return;}
   last_mode=idx-2;mode=idx+1;held=0;yaw=fraction=0;stamp=timer_read();budget=(long)timeout*18432L;
  }else{last_mode=idx;mode=idx;remaining=cfg[idx][2];}
  active_l=cfg[last_mode][0];active_r=cfg[last_mode][1];reply("OK");return;
 }
 if(count<2){reply("ERR");return;}start=input[0]=='C'?3:2;
 if(count<=start||input[start-1]!=','){reply("ERR");return;}
 for(i=start;i<=count;i++){char c=i==count?',':input[i];
  if(c==','){if(!digits||field>=4){reply("ERR");return;}v[field++]=n;n=0;digits=0;}
  else if(c>='0'&&c<='9'&&digits<4){n=n*10+(c-'0');digits++;}else{reply("ERR");return;}
 }
 if(input[0]=='C'&&field==4&&input[1]>='0'&&input[1]<='3'){
  idx=input[1]-'0';if(v[0]<1000||v[0]>1700||v[1]<1000||v[1]>1700||v[3]>500||(idx==0?v[2]!=0:v[2]<1||v[2]>150)){reply("ERR");return;}
  for(i=0;i<4;i++)cfg[idx][i]=v[i];
 }else if((input[0]=='A'||input[0]=='B')&&field==3){
  if(v[0]<1000||v[0]>1700||v[1]<1000||v[1]>1700||v[2]<1||v[2]>170){reply("ERR");return;}
  idx=input[0]-'A';slow[idx][0]=v[0];slow[idx][1]=v[1];degrees[idx]=v[2];
 }else if(input[0]=='P'&&field==4){
  if(v[0]<1||v[0]>45||v[1]<1||v[1]>50||v[2]<1||v[2]>2000||v[3]<1||v[3]>100){reply("ERR");return;}
  slow_deg=v[0];tol10=v[1];rate_limit=v[2];hold=v[3];
 }else if(input[0]=='T'&&field==3){
  if(v[0]<1||v[0]>500||v[1]>1||v[2]>1){reply("ERR");return;}
  timeout=v[0];yaw_sign=v[1]?1:-1;sign_confirmed=v[2];yaw=fraction=0;
 }else{reply("ERR");return;}reply("OK");
}
static void receive(char c){
 if(c=='!'||c==27){count=overflow=0;stop();reply("OK");return;}
 if(c=='?'){count=overflow=0;snapshot();return;}if(c=='\r')return;
 if(c=='\n'){if(overflow)reply("ERR");else command();count=overflow=0;return;}
 if(count<sizeof(input))input[count++]=c;else overflow=1;
}
void main(void){
 unsigned int frame_start;
 EA=0;
 P2_7=0;P2_6=0;
 P0_2=0;P1_4=0;
 P3_6=0;P3_4=0;P0_0=0;P2_5=0; /* Hold the four unused sonar triggers low. */
 MPU_AD0=0;MPU_SDA=1;MPU_SCL=1;
 P3_0=1;P3_1=1; /* RXD/TXD port latches released for UART mode. */
 TMOD=0x21;TH1=0xe8;TL1=0xe8;PCON=0;SCON=0x50;TR1=1;TI=1;
 T2CON=1;TH2=0;TL2=0;TR2=1;frame_start=timer_read();
 while(1){pulse_l(0U-active_l);pulse_r(0U-active_r);end_frame();if(RI){char c=SBUF;RI=0;receive(c);}sample();if(RI){char c=SBUF;RI=0;receive(c);}
  while((unsigned int)(timer_read()-frame_start)<18432U){if(RI){char c=SBUF;RI=0;receive(c);}if(sent==used&&stage)chunk();if(TI&&sent<used){TI=0;SBUF=out[sent++];}}frame_start+=18432U;
 }
}
