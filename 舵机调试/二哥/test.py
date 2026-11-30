from pathlib import Path
import subprocess,re
r=Path(__file__).resolve().parent;s=(r/'calab.c').read_text()
g=s[s.index('#define STOP_L'):s.index('static unsigned int timer_read')]
body=s[s.index('static void stop(void) {'):s.index('void main(void)')]
h=g+'''\nstatic unsigned int now;static int injected;static unsigned char ack=1;
static unsigned int timer_read(void){return now;}
static unsigned char read_raw(void){raw=injected;return ack;}
static unsigned char mpu_write_reg(unsigned char a,unsigned char b){return 0;}
static unsigned char begin_sensor(void){sensor=1;delay_frames=6;cal_count=0;budget=0;lo=32767;hi=-32767;return 1;}
'''+body
h=h.replace('__idata','').replace('__data','').replace('__code','')
h=re.sub(r'\bunsigned int\b','uint16_t',h);h=re.sub(r'\bint\b','int16_t',h);h=re.sub(r'\blong\b','int32_t',h)
h+=r'''
static void send(const char *s){while(*s)receive(*s++);}
static void tick(void){now+=18432U;sample();}
int main(void){
 assert(active_l==1400&&active_r==1400);
 static const uint16_t expected[4][4]={
  {1400,1400,0,50},{1502,1272,250,50},{1335,1331,50,50},{1461,1465,50,50}
 };
 assert(memcmp(cfg,expected,sizeof(cfg))==0);
 assert(slow[0][0]==1368&&slow[0][1]==1366&&slow[1][0]==1430&&slow[1][1]==1432);
 send("?");
 chunk();assert(used==sizeof("ERGE hz=11059200 tick=625/576us frame=20ms\n")-1);
 assert(memcmp(out,"ERGE hz=11059200 tick=625/576us frame=20ms\n",used)==0);
 const char *rows[]={
  "S,1400,1400,0000,0050\r\n","F,1502,1272,0250,0050\r\n",
  "L,1335,1331,0050,0050\r\n","R,1461,1465,0050,0050\r\n"
 };
 for(int i=0;i<4;i++){
  chunk();assert(used==strlen(rows[i])&&memcmp(out,rows[i],used)==0);
 }
 send("G4\n");assert(out[2]=='M'&&!remaining&&mode==0);
 send("I\n");assert(mode==7);injected=40;for(int i=0;i<70;i++)tick();assert(sensor==3&&bias==40&&mode==0);
 send("T,300,1,1\n");send("G4\n");assert(mode==5&&active_l==1335);injected=40;tick();assert(mode==5);
 yaw=80000;tick();assert(active_l==slow[0][0]);yaw=90000;for(int i=0;i<10;i++)tick();assert(mode==4&&reason==1&&active_l==1400);
 for(int i=0;i<50;i++)end_frame();send("G5\n");assert(mode==6&&active_l==1461);yaw=-90000;for(int i=0;i<10;i++)tick();assert(reason==1&&mode==4);
 for(int i=0;i<50;i++)end_frame();send("G4\n");ack=0;tick();assert(reason==2&&sensor==4&&mode==4&&active_l==1400);ack=1;
 for(int i=0;i<50;i++)end_frame();sensor=3;send("G4\n");now+=40000;sample();assert(reason==4&&mode==4);
 for(int i=0;i<50;i++)end_frame();sensor=3;send("G4\n");budget=1;tick();assert(reason==5&&mode==4);
 for(int i=0;i<50;i++)end_frame();send("G4\n");yaw=-6000;tick();assert(reason==6&&mode==4);
 for(int i=0;i<50;i++)end_frame();send("G4\n");yaw=92000;tick();assert(reason==7&&mode==4);
 for(int i=0;i<50;i++)end_frame();send("G4\n");send("C1,1502,1272,150,50\n");assert(out[2]=='B');send("!");assert(mode==4&&!remaining&&active_l==1400);
 for(int i=0;i<50;i++)end_frame();send("I\n");send("!");assert(sensor==0&&mode==4);
 for(int i=0;i<50;i++)end_frame();
 for(int row=1;row<=3;row++){
  char go[]={'G','0'+row,'\n',0};
  send(go);assert(mode==row&&remaining==expected[row][2]);
  assert(active_l==expected[row][0]&&active_r==expected[row][1]);
  send("?");for(int i=0;i<10;i++)chunk();
  assert(used>5&&memcmp(out,"LIVE,",5)==0&&remaining==expected[row][2]);
  for(int i=1;i<expected[row][2];i++)end_frame();
  assert(mode==row&&remaining==1);end_frame();
  assert(mode==4&&observation==50&&active_l==1400&&active_r==1400);
  for(int i=0;i<49;i++)end_frame();assert(mode==4&&observation==1);
  end_frame();assert(mode==0&&!observation);
 }
 send("C0,1340,1341,0,50\n");assert(active_l==1400&&cfg[0][0]==1340);send("!");assert(active_l==1340&&active_r==1341);
 for(int i=0;i<50;i++)end_frame();send("P,0,10,500,10\n");assert(out[2]=='E');send("A,1300,1300,171\n");assert(out[2]=='E');send("T,501,1,1\n");assert(out[2]=='E');
 for(int i=0;i<50;i++)end_frame();send("C1,1502,1272,501,50\n");assert(out[2]=='E'&&cfg[1][2]==250);send("C2,1335,1331,151,50\n");assert(out[2]=='E'&&cfg[2][2]==50);
 send("C1,xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx!");assert(!count&&!overflow&&!remaining);
 sensor=2;mode=7;cal_count=0;budget=0;lo=32767;hi=-32767;injected=0;
 for(int i=0;i<64;i++){injected=i%2?500:0;tick();}assert(sensor==4&&reason==3&&mode==0);
 sensor=3;mode=0;bias=0;injected=1310;yaw=0;fraction=0;yaw_sign=1;stamp=now;
 for(int i=0;i<50;i++)tick();assert(yaw>=9998&&yaw<=10001);
 yaw_sign=-1;yaw=0;fraction=0;for(int i=0;i<50;i++)tick();assert(yaw<=-9998&&yaw>=-10001);
 yaw=-180000;raw=-32768;bias=2000;send("?");int chunks=0;while(stage){chunk();assert(used<sizeof(out));chunks++;}assert(chunks==12);
 return 0;
}
'''
b=r/'build';(b/'checkr.c').write_text('#include <stdint.h>\n#include <stdio.h>\n#include <stdlib.h>\n#include <string.h>\n#define assert(x) do {if(!(x)){printf("FAIL line %d\\n",__LINE__);exit(1);}}while(0)\n'+h)
subprocess.run(['gcc','-std=c99','build/checkr.c','-o','build/checkrb.exe'],cwd=r,check=True)
subprocess.run([str((b/'checkrb.exe').resolve())],check=True)
print('PASS: ERGE defaults, timed forward/left/right, stop observation, settings, '
      'snapshots, MPU calibration, angle turns, and fault handling')

rom = {}
eof = False
for line in (r/'erge.hex').read_text(encoding='ascii').splitlines():
    assert line.startswith(':') and not eof, line
    record = bytes.fromhex(line[1:])
    assert len(record) >= 5 and len(record) == record[0] + 5, line
    assert sum(record) % 256 == 0, line
    start = int.from_bytes(record[1:3], 'big')
    if record[3] == 1:
        assert start == 0 and record[0] == 0, line
        eof = True
    else:
        assert record[3] == 0, line
        for address, byte in enumerate(record[4:-1], start):
            assert address < 8192 and address not in rom, line
            rom[address] = byte
assert eof and 0 in rom
print(f'PASS: HEX checksum, EOF, and 8 KB address range (0x0000-0x{max(rom):04X}, '
      f'{len(rom)} data bytes)')

# Resolve linked symbols, then verify the actual machine code in erge.hex.
listing = (b/'erge.rst').read_text(encoding='latin-1')


def address_of(label):
    match = re.search(rf'^\s*([0-9A-F]{{6}}) +\d+ +{label}:', listing, re.MULTILINE)
    assert match, label
    return int(match[1], 16)


def check_bytes(address, expected):
    actual = bytes(rom[address + offset] for offset in range(len(expected)))
    assert actual == expected, f'0x{address:04X}: {actual.hex(" ")} != {expected.hex(" ")}'


startup = address_of('___sdcc_external_startup')
main = address_of('_main')
check_bytes(0, bytes.fromhex('02 00 06'))  # Reset jumps to SDCC startup.
check_bytes(9, b'\x12' + startup.to_bytes(2, 'big'))
check_bytes(startup, bytes.fromhex('C2 92 C2 93 C2 83 C2 84 C2 82 C2 94 C2 91 75 82 00 22'))
check_bytes(3, b'\x02' + main.to_bytes(2, 'big'))
check_bytes(main, bytes.fromhex('C2 AF C2 82 C2 94 C2 92 C2 93 C2 83 C2 84'))
for label, pin in (('_pulse_l', 0x82), ('_pulse_r', 0x94)):
    pulse = bytes.fromhex(f'C2 8C C2 8D 85 83 8C 85 82 8A D2 {pin:02X} D2 8C '
                          f'30 8D FD C2 {pin:02X} C2 8C 22')
    check_bytes(address_of(label), pulse)
print('PASS: HEX pulses left P0.2 and right P1.4, and clears P1.2/P1.3 and P0.3/P0.4 at startup')
