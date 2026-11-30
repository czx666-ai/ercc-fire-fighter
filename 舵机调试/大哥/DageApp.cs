using System;
using System.IO;
using System.IO.Ports;
using System.Drawing;
using System.Text;
using System.Text.RegularExpressions;
using System.Collections.Generic;
using System.Windows.Forms;
class DageApp : Form {
 SerialPort port; ComboBox ports=new ComboBox(); Button connect;
 Label state=new Label(); TextBox log=new TextBox(), snapshot=new TextBox();
 NumericUpDown[,] fields=new NumericUpDown[4,4]; Queue<string> queue=new Queue<string>();
 System.Windows.Forms.Timer timer=new System.Windows.Forms.Timer(); StringBuilder input=new StringBuilder(), capture=new StringBuilder();
 bool waiting, expectingSnapshot, sync, dirty, refreshEditors; DateTime deadline;
 string complete="";
 const string Header="CAL3 DAGE hz=11059200 tick=625/576us frame=20ms";
 static readonly int[,] Defaults={{1410,1377,0,1000},{1505,1270,3000,1000},{1328,1324,1000,1000},{1448,1459,1000,1000}};
 static readonly int[] AngleDefaults={1369,1351,90,1429,1418,90,15,10,500,10,6000,1};
 const string Legend="CAL3单位说明：S/F/L/R=左右tick、测试帧、观察帧；A/B=左/右角度转弯的慢速左右tick、目标度数；P=减速窗口度、容限0.1度、角速度LSB、稳定帧；T=超时帧、方向符号、已人工确认；LIVE=模式、实际左右tick、剩余测试帧、观察帧；MPU=状态、估计角0.01度、原始LSB、零偏LSB、原因。1帧20ms；模式0停/1直/2定左/3定右/4观察/5角左/6角右/7校准。\r\n";

 static bool ValidSnapshot(string text) {
  string[] ls=text.Split(new[]{'\n'},StringSplitOptions.RemoveEmptyEntries);
  if(ls.Length!=12||ls[0].Trim()!=Header||ls[11].Trim()!="END")return false;
  string[] tags={"S","F","L","R","A","B","P","T","LIVE","MPU"};
  int[] counts={5,5,5,5,4,4,5,4,6,6};
  for(int i=0;i<10;i++){string[] v=ls[i+1].Trim().Split(',');if(v.Length!=counts[i]||v[0]!=tags[i])return false;for(int j=1;j<v.Length;j++){int n;if(!int.TryParse(v[j],out n))return false;}}
  return true;
 }
 NumericUpDown[] ap=new NumericUpDown[12]; CheckBox confirmed=new CheckBox(); ComboBox sign=new ComboBox(); Form angleWindow;
 static NumericUpDown Number(int min,int max,int value,int increment){NumericUpDown n=new NumericUpDown();n.Minimum=min;n.Maximum=max;n.Value=value;n.Increment=increment;return n;}
 void InitAngle(){
  angleWindow=new Form();angleWindow.Text="大哥 · MPU6050 相对角度转弯";angleWindow.ClientSize=new Size(790,630);angleWindow.Font=Font;angleWindow.FormBorderStyle=FormBorderStyle.FixedSingle;angleWindow.MaximizeBox=false;
  string[] labels={"左转慢速 左tick","左转慢速 右tick","左转目标 °","右转慢速 左tick","右转慢速 右tick","右转目标 °","减速窗口 °","误差容限 0.1°","停止角速度 LSB","稳定帧数 ×20ms","总超时 ms","方向编码(只读)"};
  for(int i=0;i<12;i++){int min=i==2||i==5||i==6||i==7||i==8||i==9?1:i==10?20:i==11?0:1000;int max=i==2||i==5?170:i==6?45:i==7?50:i==8?2000:i==9?100:i==10?10000:i==11?1:1700;
   ap[i]=Number(min,max,AngleDefaults[i],i==10?20:1);ap[i].SetBounds(195+(i/6)*385,20+(i%6)*43,165,32);ap[i].ValueChanged+=(o,e)=>{if(!sync)dirty=true;};angleWindow.Controls.Add(ap[i]);Label l=new Label();l.Text=labels[i];l.SetBounds(12+(i/6)*385,24+(i%6)*43,180,32);angleWindow.Controls.Add(l);}
  ap[11].Enabled=false;
  sign.SetBounds(20,290,310,32);sign.DropDownStyle=ComboBoxStyle.DropDownList;sign.Items.AddRange(new object[]{"+1：软件左转为正","-1：将Z轴读数反号"});sign.SelectedIndex=0;sign.SelectedIndexChanged+=(o,e)=>{ap[11].Value=sign.SelectedIndex==0?1:0;if(!sync)dirty=true;};angleWindow.Controls.Add(sign);
  confirmed.Text="已手动验证左转角度增加（必须先验证）";confirmed.SetBounds(345,290,420,32);confirmed.CheckedChanged+=(o,e)=>{if(!sync)dirty=true;};angleWindow.Controls.Add(confirmed);
  Label help=new Label();help.Text="快速输出使用主窗口左转／右转行。慢速初值取停车与对应定时转弯脉宽的中点。\r\n慢速参数尚未实车验证。先架空确认，停车时两轮应静止。\r\n点击静止校准后，保持车身不动约1.5秒。\r\n校准后手动左转车身，读取快照确认角度增加。若减少，改方向并发送后复验。\r\n勾选已验证并发送设置后可启动角度转弯。用地面参照核对实际转角。";help.SetBounds(20,340,750,165);angleWindow.Controls.Add(help);
  Action<string,int,int,Action> add=(text,x,y,action)=>{Button b=new Button();b.Text=text;b.SetBounds(x,y,170,35);b.Click+=(o,e)=>action();angleWindow.Controls.Add(b);};
  add("静止校准MPU",20,515,()=>{if(!ReadyWithSnapshot())return;queue.Enqueue("I\n");refreshEditors=false;queue.Enqueue("?");});add("发送全部设置",210,515,Apply);add("读取快照",400,515,()=>Query(true));
  add("角度左转",20,565,()=>Go(4));add("角度右转",210,565,()=>Go(5));add("停车 !",400,565,Stop);
  angleWindow.KeyPreview=true;angleWindow.KeyDown+=(o,e)=>{if(e.KeyCode==Keys.Space||e.KeyCode==Keys.Escape){Stop();e.Handled=true;e.SuppressKeyPress=true;}};
  angleWindow.FormClosing+=(o,e)=>{if(e.CloseReason==CloseReason.UserClosing){e.Cancel=true;angleWindow.Hide();}};
 }
 [STAThread] static void Main(string[] args){
  Application.EnableVisualStyles();
  if(args.Length>0&&args[0]=="--self-test"){
   string sample="CAL3 DAGE hz=11059200 tick=625/576us frame=20ms\nS,1410,1377,0000,0050\nF,1505,1270,0150,0050\nL,1328,1324,0050,0050\nR,1448,1459,0050,0050\nA,1369,1351,0090\nB,1429,1418,0090\nP,0015,0010,0500,0010\nT,0300,+0001,0000\nLIVE,0000,1410,1377,0000,0000\nMPU,0000,+0000,+0000,+0000,0000\nEND\n";
   Environment.ExitCode=1;
   if(!ValidSnapshot(sample)||ValidSnapshot(sample.Replace("CAL3 DAGE","CAL3")))return;
   using(DageApp app=new DageApp()){
    int[,] expected={{1410,1377,0,1000},{1505,1270,3000,1000},{1328,1324,1000,1000},{1448,1459,1000,1000}};
    int[] angles={1369,1351,90,1429,1418,90,15,10,500,10,6000,1};
    for(int i=0;i<4;i++)for(int j=0;j<4;j++)if(app.fields[i,j].Value!=expected[i,j])return;
    for(int i=0;i<angles.Length;i++)if(app.ap[i].Value!=angles[i])return;
    if(app.confirmed.Checked||app.sign.SelectedIndex!=0)return;
    app.fields[0,0].Value=1411;
    app.ap[0].Value=1371;
    app.expectingSnapshot=app.refreshEditors=true;
    foreach(string line in sample.TrimEnd().Split('\n'))app.Line(line);
    if(app.complete.Length==0||app.dirty||app.fields[0,0].Value!=1410||app.ap[0].Value!=1369)return;
   }
   Environment.ExitCode=0;
   return;
  }
  Application.Run(new DageApp());
 }
 Button Btn(string text,int x,int y,int w,Action action){Button b=new Button();b.Text=text;b.SetBounds(x,y,w,32);b.Click+=(s,e)=>action();Controls.Add(b);return b;}
 void LabelAt(string text,int x,int y,int w){Label l=new Label();l.Text=text;l.SetBounds(x,y,w,32);Controls.Add(l);}
 DageApp(){
  Text="大哥 · 舵机调试 CAL3";ClientSize=new Size(940,700);Font=new Font("Microsoft YaHei UI",10);FormBorderStyle=FormBorderStyle.FixedSingle;MaximizeBox=false;
  ports.SetBounds(20,20,130,30);ports.DropDownStyle=ComboBoxStyle.DropDownList;Controls.Add(ports);
  Btn("刷新串口",160,18,100,RefreshPorts);connect=Btn("连接",270,18,100,Toggle);
  LabelAt("1200 / 8N1 · 配套固件 dage.hex",390,23,530);
  LabelAt("修改只编辑待用配置；发送设置后，点击对应启动按钮才运动。先架空测试！",20,65,900);
  string[] headers={"左脉宽 tick","右脉宽 tick","测试时长 ms","停车观察 ms"};for(int j=0;j<4;j++)LabelAt(headers[j],180+j*180,108,170);
  string[] names={"停车 S","直行 F","左转 L","右转 R"};
  for(int i=0;i<4;i++){LabelAt(names[i],20,147+i*45,70);if(i>0){int row=i;Btn("+速",90,142+i*45,40,()=>Speed(row,1));Btn("−速",133,142+i*45,40,()=>Speed(row,-1));}for(int j=0;j<4;j++){
   NumericUpDown n=new NumericUpDown();n.SetBounds(180+j*180,142+i*45,155,32);n.Minimum=j<2?1000:(i==0&&j==2?0:j==2?20:0);n.Maximum=j<2?1700:j==2?3000:10000;n.Increment=j<2?1:20;n.Value=Defaults[i,j];if(i==0&&j==2)n.Enabled=false;n.ValueChanged+=(s,e)=>{if(!sync)dirty=true;};fields[i,j]=n;Controls.Add(n);
  }}
  Btn("发送全部设置",20,335,150,Apply);Btn("读取完整快照",180,335,150,()=>Query(true));Btn("复制快照",340,335,130,()=>{if(complete.Length>0)Clipboard.SetText(Legend+complete);});Btn("保存日志",480,335,120,Save);
  Btn("应用停车 / 停车 !",20,380,210,Stop);Btn("启动直行",245,380,170,()=>Go(1));Btn("启动左转",430,380,170,()=>Go(2));Btn("启动右转",615,380,170,()=>Go(3));
  LabelAt("调快提示：直行左+右−；左转两值−；右转两值+。停车只调脉宽。",20,425,910);
  Btn("MPU角度设置 / 校准",610,335,210,()=>{angleWindow.Show(this);angleWindow.BringToFront();});
  state.SetBounds(20,463,900,42);state.Text="未连接；空格/Esc发送停车。上电停车指令不保证轮子已静止。";Controls.Add(state);
  snapshot.SetBounds(20,510,450,165);snapshot.Multiline=true;snapshot.ReadOnly=true;snapshot.ScrollBars=ScrollBars.Vertical;Controls.Add(snapshot);
  log.SetBounds(480,510,440,165);log.Multiline=true;log.ReadOnly=true;log.ScrollBars=ScrollBars.Vertical;Controls.Add(log);
  KeyPreview=true;KeyDown+=(s,e)=>{if(e.KeyCode==Keys.Space||e.KeyCode==Keys.Escape){Stop();e.Handled=true;e.SuppressKeyPress=true;}};
  FormClosing+=(s,e)=>{if(Open){try{port.DiscardOutBuffer();port.Write("!");}catch{}port.Close();}};
  InitAngle();timer.Interval=20;timer.Tick+=(s,e)=>Tick();timer.Start();RefreshPorts();
 }
 bool Open{get{return port!=null&&port.IsOpen;}}
 void Append(string text){log.AppendText(DateTime.Now.ToString("HH:mm:ss.fff ")+text+Environment.NewLine);}
 bool Ready(){if(!Open){Append("请先连接串口。");return false;}if(waiting||queue.Count>0){Append("请等待当前操作回报；停车键始终可用。");return false;}return true;}
 bool ReadyWithSnapshot(){
  if(!Ready())return false;
  if(complete.Length>0)return true;
  Append("请烧录 dage.hex 并读取大哥的 CAL3 完整快照。");return false;
 }
 void RefreshPorts(){if(Open)return;ports.Items.Clear();string[] p=SerialPort.GetPortNames();Array.Sort(p);ports.Items.AddRange(p);if(p.Length>0)ports.SelectedIndex=0;}
 void Toggle(){
  if(Open){Stop();port.Close();queue.Clear();waiting=false;connect.Text="连接";state.Text="已断开；软件停车发送不等于机械已停止。";return;}
  if(ports.SelectedItem==null){Append("接入USB-TTL后刷新串口。");return;}
  try{port=new SerialPort(ports.SelectedItem.ToString(),1200,Parity.None,8,StopBits.One);port.Handshake=Handshake.None;port.DtrEnable=false;port.RtsEnable=false;port.WriteTimeout=300;port.Open();port.DiscardInBuffer();input.Clear();queue.Clear();waiting=false;complete="";snapshot.Clear();connect.Text="断开";Append("已连接 "+port.PortName);Query(true);}catch(Exception ex){Append(ex.Message);}
 }
 void Query(bool load){if(!Ready())return;refreshEditors=load;queue.Enqueue("?");}
 void Apply(){
  if(!ReadyWithSnapshot())return;
  for(int i=0;i<4;i++)for(int j=2;j<4;j++)if(fields[i,j].Value%20!=0){Append("时长必须是20ms的整数倍。");return;}
  for(int i=0;i<4;i++)queue.Enqueue("C"+i+","+fields[i,0].Value+","+fields[i,1].Value+","+(fields[i,2].Value/20)+","+(fields[i,3].Value/20)+"\n");
  for(int i=0;i<2;i++)queue.Enqueue((i==0?"A,":"B,")+ap[i*3].Value+","+ap[i*3+1].Value+","+ap[i*3+2].Value+"\n");
  queue.Enqueue("P,"+ap[6].Value+","+ap[7].Value+","+ap[8].Value+","+ap[9].Value+"\n");
  if(ap[10].Value%20!=0){queue.Clear();Append("超时须为20ms整数倍。");return;}
  queue.Enqueue("T,"+(ap[10].Value/20)+","+(sign.SelectedIndex==0?1:0)+","+(confirmed.Checked?1:0)+"\n");
  refreshEditors=true;queue.Enqueue("?");state.Text="正在发送配置；设置停车值后仍需点击应用停车。";
 }
 void Speed(int row,int delta){
  int dl=row==2?-delta:delta,dr=row==1||row==2?-delta:delta;
  fields[row,0].Value=Math.Max(fields[row,0].Minimum,Math.Min(fields[row,0].Maximum,fields[row,0].Value+dl));
  fields[row,1].Value=Math.Max(fields[row,1].Minimum,Math.Min(fields[row,1].Maximum,fields[row,1].Value+dr));
  Append((delta>0?"调快":"调慢")+"候选：只改界面待用值，发送设置后显式启动测试。");
 }
 void Go(int mode){if(!ReadyWithSnapshot())return;if(dirty){Append("有未发送修改：先点击发送全部设置。");return;}queue.Enqueue("G"+mode+"\n");refreshEditors=false;queue.Enqueue("?");}
 void Stop(){
  queue.Clear();waiting=false;expectingSnapshot=false;capture.Clear();input.Clear();
  if(!Open)return;
  try{port.DiscardOutBuffer();port.Write("!");waiting=true;deadline=DateTime.Now.AddSeconds(4);refreshEditors=false;queue.Enqueue("?");Append("发送停车 !（使用单片机已接收的停车配置）");state.Text="停车指令已发送；请观察车轮。";}catch(Exception ex){Append(ex.Message);}
 }
 void Fail(string why){queue.Clear();waiting=false;expectingSnapshot=false;Append(why);if(Open){try{port.DiscardOutBuffer();port.Write("!");}catch{}}state.Text="操作失败，已尝试停车。检查连线、版本，并观察车轮。";}
 void Line(string line){
  Append(line);
  if(line=="TURNERR"){queue.Clear();waiting=false;expectingSnapshot=false;state.Text="角度转弯已拒绝。两轮慢速脉宽须各自位于停车和对应定时转弯值之间。";return;}
  if(line=="ERR"||line=="BUSY"||line=="MPUERR"){queue.Clear();waiting=false;expectingSnapshot=false;state.Text=line=="BUSY"?"正在测试或停车观察，稍后读取状态再操作。":line=="MPUERR"?"MPU未就绪或方向未确认：先静止校准，并手动检查方向。":"命令被拒绝：核对参数和固件。";return;}
  if(!expectingSnapshot){if(line=="OK")waiting=false;return;}
  if(line.StartsWith("CAL3 ")){capture.Clear();capture.AppendLine(line);return;}
  if(capture.Length==0)return;
  capture.AppendLine(line);if(line!="END")return;
  string text=capture.ToString();waiting=false;expectingSnapshot=false;
  if(!ValidSnapshot(text)){complete="";snapshot.Clear();Fail("快照格式不匹配，请烧录大哥的 dage.hex。");return;}
  complete=text;snapshot.Text=Legend+text;
  string[] lines=text.Split(new[]{'\n'},StringSplitOptions.RemoveEmptyEntries);
  try {
   if(refreshEditors){sync=true;for(int i=0;i<4;i++){string[] v=lines[i+1].Trim().Split(',');for(int j=0;j<4;j++)fields[i,j].Value=int.Parse(v[j+1])*(j>=2?20:1);}
    for(int i=0;i<2;i++){string[] v=lines[i+5].Trim().Split(',');for(int j=0;j<3;j++)ap[i*3+j].Value=int.Parse(v[j+1]);}
    string[] p=lines[7].Trim().Split(',');for(int j=0;j<4;j++)ap[6+j].Value=int.Parse(p[j+1]);
    string[] t=lines[8].Trim().Split(',');ap[10].Value=int.Parse(t[1])*20;sign.SelectedIndex=int.Parse(t[2])==1?0:1;confirmed.Checked=int.Parse(t[3])==1;sync=false;dirty=false;
   }
   string[] m=lines[10].Trim().Split(',');string[] vLive=lines[9].Trim().Split(',');
   state.Text="模式="+vLive[1]+"；MPU状态="+m[1]+"；MPU估计角="+(int.Parse(m[2])/100.0).ToString("F2")+"°；原因="+m[5]+"（均为快照）";
  } catch(Exception){sync=false;complete="";snapshot.Clear();Fail("参数范围异常，请核对配套固件。");}

 }
 void Tick(){
  if(!Open)return;
  try{
   foreach(char c in port.ReadExisting()){if(c=='\n'){string line=input.ToString().Trim();input.Clear();if(line.Length>0)Line(line);}else if(input.Length<512)input.Append(c);else input.Clear();}
   if(waiting&&DateTime.Now>deadline){Fail("回报超时：已取消待发命令。");return;}
   if(!waiting&&queue.Count>0){string command=queue.Dequeue();expectingSnapshot=command=="?";capture.Clear();port.Write(command);Append("发送 "+command.Trim());waiting=true;deadline=DateTime.Now.AddSeconds(expectingSnapshot?8:4);}
  }catch(Exception ex){Fail("串口异常："+ex.Message);try{port.Close();}catch{}connect.Text="连接";}
 }
 void Save(){using(SaveFileDialog d=new SaveFileDialog()){d.Filter="文本日志|*.txt";d.FileName="dage-"+DateTime.Now.ToString("yyyyMMdd-HHmmss")+".txt";if(d.ShowDialog()==DialogResult.OK)File.WriteAllText(d.FileName,"最新已读取快照（可能早于当前编辑）\r\n"+Legend+complete+"\r\n操作日志\r\n"+log.Text,Encoding.UTF8);}}
}
