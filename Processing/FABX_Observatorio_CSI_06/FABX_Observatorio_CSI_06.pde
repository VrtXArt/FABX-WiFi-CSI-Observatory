import processing.serial.*;
import java.util.ArrayList;
import java.io.File;
import java.io.PrintWriter;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.io.BufferedReader;
import java.io.InputStreamReader;
import java.io.OutputStream;
import java.nio.charset.StandardCharsets;
import java.util.concurrent.TimeUnit;

// FABX AI Lab — Observatorio CSI 06
// Processing 4 / biblioteca Serial. Sem alteracoes no firmware.
// Recebe CSV CSI_DATA do receptor ESP32 (384 inteiros = 192 pares I/Q).
// Indicadores numericos: 500 ms. Analise: 120 ms. Escala movel: ~5 s.
// 06: ordem Q,I; mascara first_word_invalid; fase sem pares nulos.
// 05: registro CSI I/Q por mensagem + visualizacao espectral V.
// 192 pares I/Q recebidos, SEM pressupor 192 subportadoras validas.
// 1..6: comportamento da esfera | ESPACO: pausa esfera | R: limpa referencias | S: imagem

final String PORTA = "/dev/ttyACM0";
final int BAUD = 921600;
final int N = 192;
final int ANALISE_MS = 120;
final int NUMEROS_MS = 500;
final int REFERENCIA_JANELAS = 42;  // aproximadamente 5 s a 120 ms
final int HISTORICO = 150;
// Diagnostico: amostra de indicadores e estado visual a cada 500 ms.
final int LOG_MS = 500;
PrintWriter csvLog = null;
PrintWriter csiBrutoLog = null;
int pacotesBrutos = 0, ultimoFlushBruto = 0;
String caminhoBruto = "";
boolean mostrarEspectro = false;
float[] espectroAtual = new float[N];
String idSessao = "";
String pastaRegistros = "";
int inicioLog = 0, ultimoLog = 0, registrosLog = 0;
int validosInicio = 0, invalidosInicio = 0;
boolean gravando = false;
Process processoVideo = null;
String caminhoVideo = "";
String caminhoLogFFmpeg = "";
String estadoVideo = "nao iniciado";
long bytesVideo = 0;
String erroVideo = "";
String avisoLog = "G: iniciar CSV + MP4";

Serial porta;
volatile int linhasSerial=0, linhasCSI=0;
float[] iVals = new float[N], qVals = new float[N], amplitudes = new float[N], fases = new float[N];
float somaRSSI = 0, somaAmp = 0;
float[] somaAmpPorPar = new float[N], somaQuadAmpPorPar = new float[N];
int[] contagemPar = new int[N];
int primeiroParValido = N;
boolean faseValida = false;
int amostrasJanela = 0, validos = 0, invalidos = 0;
float rssi = -80, ampMedia = 0, mediaI = 0, mediaQ = 0, faseCircular = 0;
float diferenca = 0, variabilidade = 0, ampAnterior = Float.NaN;
float[] valores = new float[6];
float[] valoresExibidos = new float[6];
float[] minExibido = new float[6], maxExibido = new float[6], mediaExibida = new float[6];
float iqIExibido = 0, iqQExibido = 0;
float normAtual = .5;
int inicioJanela, inicioNumeros, inicioTaxa, validosTaxa, taxa = 0, controle = 1;
boolean pronto = false, pausa = false;
String estado = "Aguardando CSI_DATA...";
ArrayList<Float>[] series = (ArrayList<Float>[]) new ArrayList[6];
ArrayList<Float>[] recentes = (ArrayList<Float>[]) new ArrayList[6];
ArrayList<PVector> trilha = new ArrayList<PVector>();
float esferaX = 1010, esferaY = 495, diametro = 38, brilho = 190;
float alvoX = 1010, alvoY = 495, alvoDiametro = 38, alvoBrilho = 190;
float ultimaX = 1010, ultimaY = 495;
int corAzul, corVerde, corLaranja, corRoxo, corRosa, corAmarelo;

void settings() { size(1320, 850, P2D); }

void setup() {
  surface.setTitle("FABX AI Lab | Observatorio CSI 06");
  frameRate(60);
  textFont(createFont("SansSerif", 14));
  for (int k=0; k<6; k++) { series[k]=new ArrayList<Float>(); recentes[k]=new ArrayList<Float>(); }
  corAzul=color(80,210,255); corVerde=color(110,240,170);
  corLaranja=color(240,170,90); corRoxo=color(195,145,255);
  corRosa=color(255,125,160); corAmarelo=color(255,215,105);
  inicioJanela=inicioNumeros=inicioTaxa=millis();
  pastaRegistros = System.getProperty("user.home") + "/Desktop/FABX_Observatorio_CSI_Registros";
  try {
    porta=new Serial(this, PORTA, BAUD);
    porta.bufferUntil('\n');
    estado="Porta aberta: " + PORTA;
  } catch (Exception e) {
    estado="ERRO NA PORTA: " + e.getMessage();
    println(estado);
  }
}

// A biblioteca Serial chama serialEvent quando encontra uma linha completa.
// A sincronizacao evita leitura parcial de acumuladores pelo draw().
synchronized void serialEvent(Serial origem) {
  String linha=origem.readStringUntil('\n');
  if (linha==null) return;
  linhasSerial++;
  if (linhasSerial<=5) println("SERIAL: "+linha.substring(0,min(180,linha.length())));
  linha=trim(linha);
  if (!linha.startsWith("CSI_DATA,")) return;
  linhasCSI++;
  int abre=linha.indexOf('['), fecha=linha.lastIndexOf(']');
  if (abre<0 || fecha<abre) { invalidos++; return; }
  String[] meta=split(linha.substring(0,abre), ',');
  String[] dados=split(linha.substring(abre+1,fecha), ',');
  if (meta.length<24 || dados.length!=384) { invalidos++; return; }
  try {
    int comprimento=Integer.parseInt(trim(meta[22]));
    float novoRSSI=Float.parseFloat(trim(meta[3]));
    if (comprimento!=384 || !Float.isFinite(novoRSSI)) { invalidos++; return; }
    int flag=Integer.parseInt(trim(meta[23]));
    if (flag!=0 && flag!=1) { invalidos++; return; }
    int[] bruto=new int[2*N];
    for (int j=0;j<2*N;j++) bruto[j]=Integer.parseInt(trim(dados[j]));
    // Somente apos validar todo o pacote, atualizar estado e acumuladores.
    primeiroParValido=flag==1 ? 2 : 0;
    float soma=0, si=0, sq=0, cosF=0, sinF=0;
    int nFase=0;
    for (int j=0; j<N; j++) {
      if (j<primeiroParValido) {
        iVals[j]=qVals[j]=amplitudes[j]=fases[j]=espectroAtual[j]=0;
        continue;
      }
      float q=bruto[2*j], i=bruto[2*j+1];
      float a=sqrt(i*i+q*q), f=atan2(q,i);
      iVals[j]=i; qVals[j]=q; amplitudes[j]=a; fases[j]=f;
      espectroAtual[j]=a;
      soma+=a; si+=i; sq+=q;
      if (a>0) { cosF+=i/a; sinF+=q/a; nFase++; }
      somaAmpPorPar[j]+=a; somaQuadAmpPorPar[j]+=a*a; contagemPar[j]++;
    }
    int nValidos=N-primeiroParValido;
    rssi=novoRSSI; ampMedia=soma/nValidos; mediaI=si/nValidos; mediaQ=sq/nValidos;
    faseValida=nFase>0 && sqrt(cosF*cosF+sinF*sinF)>1e-6*nFase;
    faseCircular=faseValida ? atan2(sinF,cosF) : Float.NaN;
    somaRSSI+=rssi; somaAmp+=ampMedia;
    amostrasJanela++; validos++; pronto=true;
    if (gravando && csiBrutoLog != null) {
      StringBuilder linhaBruta = new StringBuilder(2800);
      linhaBruta.append(millis()-inicioLog).append(',').append(novoRSSI).append(',').append(flag);
      for (int j=0; j<384; j++) linhaBruta.append(',').append(trim(dados[j]));
      csiBrutoLog.println(linhaBruta.toString());
      pacotesBrutos++;
    }
  } catch (Exception e) { invalidos++; }
}

synchronized void atualizarAnalise() {
  int agora=millis();
  if (agora-inicioJanela<ANALISE_MS) return;
  inicioJanela=agora;
  if (amostrasJanela==0) return;
  float mediaRSSI=somaRSSI/amostrasJanela;
  float mediaAmplitude=somaAmp/amostrasJanela;
  float somaDesvios=0;
  int nDesvios=0;
  for (int j=0; j<N; j++) {
    if (contagemPar[j]>0) {
      float m=somaAmpPorPar[j]/contagemPar[j];
      somaDesvios+=sqrt(max(0,somaQuadAmpPorPar[j]/contagemPar[j]-m*m));
      nDesvios++;
    }
    somaAmpPorPar[j]=0; somaQuadAmpPorPar[j]=0; contagemPar[j]=0;
  }
  variabilidade=nDesvios>0 ? somaDesvios/nDesvios : 0;
  diferenca=Float.isNaN(ampAnterior) ? 0 : mediaAmplitude-ampAnterior;
  ampAnterior=mediaAmplitude;
  valores[0]=mediaRSSI;
  valores[1]=mediaAmplitude;
  valores[2]=mediaI;
  valores[3]=faseCircular;
  valores[4]=diferenca;
  valores[5]=variabilidade;
  for (int k=0; k<6; k++) {
    if (!Float.isFinite(valores[k])) continue;
    adicionar(series[k],valores[k],HISTORICO);
    adicionar(recentes[k],valores[k],REFERENCIA_JANELAS);
  }
  somaRSSI=0; somaAmp=0; amostrasJanela=0;
  atualizarAlvo();
}

void adicionar(ArrayList<Float> lista, float v, int limite) {
  lista.add(v);
  if (lista.size()>limite) lista.remove(0);
}

float normalizar(int indice, float v) {
  ArrayList<Float> lista=recentes[indice];
  if (lista.size()<3) return .5;
  float minimo=Float.POSITIVE_INFINITY, maximo=Float.NEGATIVE_INFINITY;
  for (float item:lista) { minimo=min(minimo,item); maximo=max(maximo,item); }
  if (maximo-minimo<.0001) return .5;
  return constrain((v-minimo)/(maximo-minimo),0,1);
}

void atualizarAlvo() {
  float xMin=805, xMax=1260, yMin=305, yMax=690;
  if (!Float.isFinite(valores[controle-1])) return;
  normAtual=normalizar(controle-1,valores[controle-1]);
  if (pausa) return;
  if (controle==1) {
    alvoX=lerp(xMin,xMax,normAtual); alvoY=495;
  } else if (controle==2) {
    alvoX=1032; alvoY=lerp(yMax,yMin,normAtual);
  } else if (controle==3) {
    alvoX=lerp(xMin,xMax,normalizar(2,mediaI));
    // Q recebe escala propria da nuvem atual (faixa ilustrativa de -80 a 80).
    // Nao e estimativa de posicao fisica.
    alvoY=lerp(yMax,yMin,constrain((mediaQ+80)/160.0,0,1));
  } else if (controle==4) {
    if (!faseValida) return;
    alvoX=1032+cos(faseCircular)*190;
    alvoY=495+sin(faseCircular)*150;
  } else if (controle==5) {
    alvoX=1032; alvoY=495;
    alvoDiametro=lerp(18,115,normAtual);
  } else if (controle==6) {
    alvoX=1032; alvoY=495;
    alvoBrilho=lerp(30,255,normAtual);
  }
}

synchronized void atualizarNumeros() {
  if (millis()-inicioNumeros<NUMEROS_MS) return;
  inicioNumeros=millis();
  for (int k=0; k<6; k++) {
    ArrayList<Float> lista=recentes[k];
    if (lista.isEmpty()) continue;
    float mn=Float.POSITIVE_INFINITY,mx=Float.NEGATIVE_INFINITY,soma=0;
    for (float v:lista) { mn=min(mn,v); mx=max(mx,v); soma+=v; }
    minExibido[k]=mn; maxExibido[k]=mx; mediaExibida[k]=soma/lista.size();
    if (k==3) {
      float cx=0, sy=0;
      for (float v:lista) { cx+=cos(v); sy+=sin(v); }
      mediaExibida[k]=sqrt(cx*cx+sy*sy)>1e-6*lista.size() ? atan2(sy,cx) : Float.NaN;
    }
    valoresExibidos[k]=valores[k];
  }
  iqIExibido=mediaI; iqQExibido=mediaQ;
}

void draw() {
  background(11,17,29);
  atualizarAnalise();
  atualizarNumeros();
  if (millis()-inicioTaxa>=1000) {
    taxa=round(1000.0*(validos-validosTaxa)/(millis()-inicioTaxa));
    validosTaxa=validos; inicioTaxa=millis();
  }
  esferaX=lerp(esferaX,alvoX,.16);
  esferaY=lerp(esferaY,alvoY,.16);
  diametro=lerp(diametro,alvoDiametro,.16);
  brilho=lerp(brilho,alvoBrilho,.16);
  if (!pausa && dist(esferaX,esferaY,ultimaX,ultimaY)>.6) {
    trilha.add(new PVector(esferaX,esferaY));
    if (trilha.size()>75) trilha.remove(0);
    ultimaX=esferaX; ultimaY=esferaY;
  }
  if (gravando && processoVideo != null && !processoVideo.isAlive()) {
    erroVideo = "FFmpeg terminou durante a gravacao; consulte log FFmpeg";
    pararGravacao();
  }
  if (gravando && millis()-ultimoLog>=LOG_MS) registrarCSV();
  if (gravando && csiBrutoLog!=null && millis()-ultimoFlushBruto>=1000) {
    synchronized(this) { csiBrutoLog.flush(); }
    ultimoFlushBruto=millis();
  }
  fill(235); textSize(25); text("FABX  /  OBSERVATORIO CSI 06",26,39);
  fill(147,172,194); textSize(13);
  text(estado+"    |    CSI/s: "+taxa+"    |    validos: "+validos+"    |    invalidos: "+invalidos+"    |    linhas: "+linhasSerial+"    |    CSI: "+linhasCSI,27,65);
  fill(gravando ? color(255,100,100) : color(145,174,195)); textSize(12);
  text(gravando ? "REC CSV + MP4  |  "+idSessao+"  |  "+registrosLog+" registros  |  G para parar" : avisoLog, 745, 90);
  if (!pronto) { fill(255,175,80); text("Aguardando mensagens CSI_DATA completas (384 valores)...",27,90); }
  painel(0,0,0,"RSSI / intensidade",corAzul);
  painel(1,0,1,"Amplitude media CSI",corVerde);
  painel(0,1,2,"Componentes I / Q",corLaranja);
  painel(1,1,3,"Fases CSI (brutas)",corRoxo);
  painel(0,2,4,"Diferenca temporal",corRosa);
  painel(1,2,5,"Variabilidade na janela",corAmarelo);
  painelEsfera();
  fill(148,169,191); textSize(12);
  text("Clique ou 1-6: controle    V: espectro/esfera    ESPACO: pausa    R: referencias    S: imagem    G: gravar",28,height-12);
}

void painel(int col,int row,int indice,String titulo,int cor) {
  float x=24+col*355,y=100+row*216,w=340,h=200;
  noStroke(); fill(23,32,49); rect(x,y,w,h,12);
  if (controle==indice+1) { noFill(); stroke(cor); strokeWeight(2); rect(x+1,y+1,w-2,h-2,12); }
  fill(cor); textSize(15); text((indice+1)+"  "+titulo,x+14,y+25);
  fill(225); textSize(13);
  if (indice==2) {
    text("I: "+nf(iqIExibido,1,2)+"    Q: "+nf(iqQExibido,1,2),x+14,y+46);
  } else if (indice==3) {
    text("Fase circular: "+nf(valoresExibidos[3],1,2)+" rad",x+14,y+46);
  } else {
    String unidade=(indice==0)?" dBm":"";
    text("Atual: "+nf(valoresExibidos[indice],1,2)+unidade,x+14,y+46);
  }
  fill(154,177,199); textSize(11);
  text("5s min "+nf(minExibido[indice],1,2)+"   max "+nf(maxExibido[indice],1,2)+"   med "+nf(mediaExibida[indice],1,2),x+14,y+62);
  if (indice==2) {
    stroke(55,80,105); line(x+170,y+77,x+170,y+188); line(x+20,y+133,x+320,y+133);
    noStroke(); fill(cor,170);
    for (int j=0;j<N;j+=2) {
      if (j<primeiroParValido) continue;
      float px=constrain(x+170+iVals[j]*1.1,x+20,x+320);
      float py=constrain(y+133-qVals[j]*.75,y+77,y+188);
      circle(px,py,4);
    }
  } else if (indice==3) {
    stroke(cor,105);
    for (int j=0;j<N;j+=3) {
      if (j<primeiroParValido || amplitudes[j]==0) continue;
      float xx=x+170+cos(fases[j])*min(54,amplitudes[j]);
      float yy=y+135+sin(fases[j])*min(54,amplitudes[j]);
      line(x+170,y+135,xx,yy);
    }
    stroke(255); strokeWeight(2);
    if (faseValida && Float.isFinite(valoresExibidos[3])) line(x+170,y+135,x+170+cos(valoresExibidos[3])*48,y+135+sin(valoresExibidos[3])*48);
  } else {
    ArrayList<Float> hist=series[indice];
    if (hist.size()<2) return;
    float mn=Float.POSITIVE_INFINITY,mx=Float.NEGATIVE_INFINITY;
    for (float z:hist) { mn=min(mn,z); mx=max(mx,z); }
    if (mx-mn<.0001) { mn-=1; mx+=1; }
    noFill(); stroke(cor); strokeWeight(1.7);
    beginShape();
    for (int j=0;j<hist.size();j++) {
      float px=map(j,0,hist.size()-1,x+15,x+w-15);
      float py=map(hist.get(j),mn,mx,y+h-14,y+80);
      vertex(px,py);
    }
    endShape();
  }
}

void painelEsfera() {
  float x=742,y=100,w=554,h=632;
  noStroke(); fill(21,29,44); rect(x,y,w,h,15);
  fill(232); textSize(19); text("ESFERA  /  EXPERIMENTO VISUAL",x+20,y+33);
  fill(151,176,196); textSize(14);
  String[] nomes={"RSSI -> X", "Amplitude -> Y", "I/Q -> X e Y", "Fase -> angulo", "Diferenca -> tamanho", "Variabilidade -> luminosidade"};
  text("Controle "+controle+": "+nomes[controle-1],x+20,y+59);
  text("Analise: "+ANALISE_MS+" ms    Numeros: "+NUMEROS_MS+" ms"+(pausa?"  [PAUSADA]":""),x+20,y+82);
  stroke(46,63,82); line(x+18,y+100,x+w-18,y+100);
  if (mostrarEspectro) { painelEspectro(x,y,w,h); return; }
  noStroke(); fill(35,47,68); rect(x+20,y+120,w-40,h-150,12);
  stroke(56,75,98); strokeWeight(1);
  line(1032,285,1032,704); line(776,495,1290,495);
  noFill(); stroke(72,93,120,90); ellipse(1032,495,380,300);
  if (trilha.size()>1) {
    noFill(); stroke(110,230,255,125); strokeWeight(2); beginShape();
    for (PVector p:trilha) vertex(p.x,p.y);
    endShape();
  }
  noStroke(); fill(70,195,255,45); circle(esferaX,esferaY,diametro+30);
  fill(75,200,255,constrain(brilho,0,255)); circle(esferaX,esferaY,diametro);
  fill(182,203,222); textSize(13);
  text("Entrada: "+nf(valoresExibidos[controle-1],1,2)+"    Escala 5s: "+nf(normAtual,1,2),x+20,y+h-53);
  text("Esfera: X "+nf(esferaX,1,0)+"   Y "+nf(esferaY,1,0)+"   diam "+nf(diametro,1,0)+"   luz "+nf(brilho,1,0),x+20,y+h-33);
  fill(148,169,191); textSize(11);
  text("Mapeamento artistico: nao indica direcao fisica do movimento humano.",x+20,y+h-12);
}

// Perfil instantaneo das 192 posicoes I/Q recebidas.
// O indice e o da mensagem, nao um indice fisico de subportadora validado.
synchronized void painelEspectro(float x,float y,float w,float h) {
  float gx=x+30, gy=y+138, gw=w-60, gh=h-215;
  noStroke(); fill(35,47,68); rect(gx,gy,gw,gh,10);
  float teto=1;
  for (int j=0;j<N;j++) teto=max(teto,espectroAtual[j]);
  stroke(70,90,116); strokeWeight(1);
  for (int k=1;k<5;k++) line(gx,gy+gh*k/5,gx+gw,gy+gh*k/5);
  noFill(); stroke(corVerde); strokeWeight(1.5);
  beginShape();
  for (int j=0;j<N;j++) {
    if (j<primeiroParValido) continue;
    float px=gx+gw*j/(N-1.0);
    float py=gy+gh-8-(gh-20)*espectroAtual[j]/teto;
    vertex(px,py);
  }
  endShape();
  fill(170,194,215); textSize(12);
  text("Indice I/Q: 0 a 191   |   amplitude = sqrt(I²+Q²)",gx,gy+gh+23);
  text("Escala vertical automatica  |  pico: "+nf(teto,1,1),gx,gy+gh+44);
  text("V alterna espectro e esfera. O espectro mostra o ultimo pacote valido.",gx,gy+gh+70);
}

void selecionarControle(int n) {
    controle=n;
    alvoX=esferaX=1032; alvoY=esferaY=495;
    alvoDiametro=diametro=38; alvoBrilho=brilho=190;
    trilha.clear(); ultimaX=esferaX; ultimaY=esferaY;
    atualizarAlvo();
}
void mousePressed() {
  for (int row=0;row<3;row++) for (int col=0;col<2;col++) {
    int x=24+col*355, y=100+row*216;
    if (mouseX>=x && mouseX<x+340 && mouseY>=y && mouseY<y+200) {
      selecionarControle(row*2+col+1); return;
    }
  }
}
void keyPressed() {
  if (key>='1' && key<='6') {
    selecionarControle(key-'0');
  } else if (key==' ') {
    pausa=!pausa;
    if (!pausa) atualizarAlvo();
  } else if (key=='r' || key=='R') {
    for (int k=0;k<6;k++) recentes[k].clear();
    trilha.clear();
  } else if (key=='v' || key=='V') {
    mostrarEspectro=!mostrarEspectro;
  } else if (key=='g' || key=='G') {
    if (gravando) pararGravacao(); else iniciarGravacao();
  } else if (key=='s' || key=='S') {
    saveFrame("FABX_CSI_Observatorio_06_####.png");
  }
}

// Arquivos CSV e TXT sao criados somente ao pressionar G.
String tempoId() {
  return new SimpleDateFormat("yyyyMMdd_HHmmss").format(new Date());
}

// Descobre a janela atual pelo titulo; nao reutiliza IDs de execucoes anteriores.
String localizarJanela() throws Exception {
  Process p = new ProcessBuilder("xwininfo", "-name", "FABX AI Lab | Observatorio CSI 06")
    .redirectErrorStream(true).start();
  BufferedReader leitor = new BufferedReader(new InputStreamReader(p.getInputStream(), StandardCharsets.UTF_8));
  String linha, id = null;
  while ((linha = leitor.readLine()) != null) {
    if (linha.contains("Window id:")) {
      java.util.regex.Matcher m = java.util.regex.Pattern.compile("0x[0-9a-fA-F]+").matcher(linha);
      if (m.find()) id = m.group();
    }
  }
  if (!p.waitFor(3, TimeUnit.SECONDS)) { p.destroyForcibly(); throw new RuntimeException("xwininfo excedeu 3 s"); }
  if (p.exitValue()!=0 || id==null) throw new RuntimeException("Janela do Observatorio 06 nao encontrada pelo xwininfo");
  return id;
}

void iniciarGravacao() {
  File csv = null;
  try {
    File raiz = new File(pastaRegistros);
    File csvDir = new File(raiz, "CSV");
    File relDir = new File(raiz, "Relatorios");
    File videoDir = new File(raiz, "Videos");
    if (!csvDir.isDirectory() && !csvDir.mkdirs()) throw new RuntimeException("Falha criando pasta CSV");
    if (!relDir.isDirectory() && !relDir.mkdirs()) throw new RuntimeException("Falha criando pasta Relatorios");
    if (!videoDir.isDirectory() && !videoDir.mkdirs()) throw new RuntimeException("Falha criando pasta Videos");
    String idJanela = localizarJanela();
    idSessao = "CSI_" + tempoId();
    caminhoVideo = new File(videoDir, idSessao + ".mp4").getAbsolutePath();
    caminhoLogFFmpeg = new File(relDir, idSessao + "_ffmpeg.txt").getAbsolutePath();
    estadoVideo = "iniciando";
    erroVideo = "";
    bytesVideo = 0;
    // Captura somente a janela Processing; nao captura audio ou desktop completo.
    ProcessBuilder pb = new ProcessBuilder(
      "/usr/bin/ffmpeg", "-hide_banner", "-nostdin", "-loglevel", "info",
      "-f", "x11grab", "-window_id", idJanela,
      "-framerate", "20", "-video_size", "1320x850", "-i", System.getenv("DISPLAY"),
      "-c:v", "libx264", "-preset", "ultrafast", "-crf", "23", "-pix_fmt", "yuv420p",
      "-y", caminhoVideo);
    // -nostdin impede finalizar por 'q'; usamos sinal SIGINT para finalizar MP4.
    pb.redirectErrorStream(true);
    pb.redirectOutput(new File(caminhoLogFFmpeg));
    processoVideo = pb.start();
    Thread.sleep(700); // verifica falha imediata (ex.: ID, codec, display)
    if (!processoVideo.isAlive()) {
      int codigo = processoVideo.exitValue();
      processoVideo = null;
      throw new RuntimeException("FFmpeg encerrou ao iniciar (codigo " + codigo + "); consulte " + caminhoLogFFmpeg);
    }
    estadoVideo = "gravando";
    csv = new File(csvDir, idSessao + ".csv");
    caminhoBruto = new File(csvDir, idSessao + "_CSI_BRUTO.csv").getAbsolutePath();
    csiBrutoLog = createWriter(caminhoBruto);
    StringBuilder cabecalhoBruto=new StringBuilder("tempo_ms,rssi_dbm,first_word_invalid");
    for (int j=0;j<N;j++) cabecalhoBruto.append(",q_").append(j).append(",i_").append(j);
    csiBrutoLog.println(cabecalhoBruto.toString());
    csiBrutoLog.flush();
    pacotesBrutos=0; ultimoFlushBruto=millis();
    csvLog = createWriter(csv.getAbsolutePath());
    csvLog.println("tempo_ms,tempo_s,controle,pausa,rssi_dbm,amplitude_media,iq_i_media,iq_q_media,fase_circular_rad,diferenca_amplitude,variabilidade,norm_controle,esfera_x,esfera_y,esfera_diametro,esfera_luminosidade,csi_validos_total,csi_invalidos_total,csi_por_segundo,rssi_min5s,rssi_max5s,rssi_media5s,amplitude_min5s,amplitude_max5s,amplitude_media5s,variabilidade_min5s,variabilidade_max5s,variabilidade_media5s");
    csvLog.flush();
    inicioLog = ultimoLog = millis();
    validosInicio = validos;
    invalidosInicio = invalidos;
    registrosLog = 0;
    gravando = true;
    avisoLog = "REC CSV + MP4";
    println("FABX SESSAO INICIO: " + idSessao);
    println("CSV: " + csv.getAbsolutePath());
    println("CSI BRUTO: " + caminhoBruto);
    println("MP4: " + caminhoVideo);
  } catch (Exception e) {
    if (csvLog != null) { csvLog.close(); csvLog = null; }
    if (csiBrutoLog != null) { csiBrutoLog.close(); csiBrutoLog = null; }
    if (processoVideo != null && processoVideo.isAlive()) {
      processoVideo.destroy();
      try { if (!processoVideo.waitFor(3,TimeUnit.SECONDS)) processoVideo.destroyForcibly(); }
      catch (Exception ignorado) { processoVideo.destroyForcibly(); }
    }
    processoVideo = null;
    gravando = false;
    estadoVideo = "falha ao iniciar";
    erroVideo = e.getMessage();
    avisoLog = "ERRO VIDEO/CSV: " + erroVideo;
    println(avisoLog);
  }
}

float[] resumo(int indice) {
  ArrayList<Float> lista = recentes[indice];
  if (lista.isEmpty()) return new float[]{Float.NaN,Float.NaN,Float.NaN};
  float mn=Float.POSITIVE_INFINITY, mx=Float.NEGATIVE_INFINITY, sum=0;
  for (float v:lista) { mn=min(mn,v); mx=max(mx,v); sum+=v; }
  return new float[]{mn,mx,sum/lista.size()};
}

void registrarCSV() {
  if (!gravando || csvLog==null) return;
  ultimoLog=millis();
  float[] rr=resumo(0), aa=resumo(1), vv=resumo(5);
  String[] campos = {
    str(ultimoLog-inicioLog), nf((ultimoLog-inicioLog)/1000.0,1,3),
    str(controle), str(pausa),
    str(valores[0]),str(valores[1]),str(mediaI),str(mediaQ),str(valores[3]),str(valores[4]),str(valores[5]),
    str(normAtual),str(esferaX),str(esferaY),str(diametro),str(brilho),
    str(validos),str(invalidos),str(taxa),
    str(rr[0]),str(rr[1]),str(rr[2]),
    str(aa[0]),str(aa[1]),str(aa[2]),
    str(vv[0]),str(vv[1]),str(vv[2])
  };
  csvLog.println(join(campos, ","));
  csvLog.flush(); // evita perder o registro se a janela for fechada inesperadamente
  registrosLog++;
}

synchronized void pararGravacao() {
  if (!gravando) return;
  gravando = false;
  if (csvLog != null) { csvLog.flush(); csvLog.close(); csvLog = null; }
  if (csiBrutoLog != null) { csiBrutoLog.flush(); csiBrutoLog.close(); csiBrutoLog = null; }
  estadoVideo = "finalizando";
  int codigoVideo = -999;
  try {
    if (processoVideo != null) {
      // Encerramento normal via SIGINT para que o FFmpeg finalize o container MP4.
      // O comando 'kill' envia sinal somente ao processo FFmpeg criado pelo sketch.
      long pid = processoVideo.pid();
      Process sinal = new ProcessBuilder("/usr/bin/kill", "-INT", Long.toString(pid)).start();
      if (!sinal.waitFor(3, TimeUnit.SECONDS) || sinal.exitValue()!=0)
        throw new RuntimeException("Nao foi possivel enviar SIGINT ao FFmpeg");
      if (!processoVideo.waitFor(8, TimeUnit.SECONDS)) {
        processoVideo.destroy();
        if (!processoVideo.waitFor(3, TimeUnit.SECONDS)) processoVideo.destroyForcibly();
        throw new RuntimeException("FFmpeg nao finalizou em 8 segundos");
      }
      codigoVideo = processoVideo.exitValue();
    }
  } catch (Exception e) {
    erroVideo = e.getMessage();
    if (processoVideo != null && processoVideo.isAlive()) processoVideo.destroyForcibly();
  }
  processoVideo = null;
  File video = new File(caminhoVideo);
  bytesVideo = video.isFile() ? video.length() : 0;
  // SIGINT pode resultar em 255 no FFmpeg, mesmo quando o MP4 foi finalizado.
  estadoVideo = bytesVideo > 0 ? "arquivo gerado; conferir reproducao" : "arquivo ausente ou vazio";
  String destino = pastaRegistros + "/Relatorios/" + idSessao + ".txt";
  try {
    PrintWriter rel = createWriter(destino);
    rel.println("FABX AI Lab - Observatorio CSI 06 - Relatorio de sessao");
    rel.println("Sessao: " + idSessao);
    rel.println("Porta: " + PORTA + "  baud: " + BAUD);
    rel.println("Analise: " + ANALISE_MS + " ms; CSV: " + LOG_MS + " ms");
    rel.println("Duracao: " + nf((millis()-inicioLog)/1000.0,1,2) + " s");
    rel.println("Linhas CSV resumido: " + registrosLog);
    rel.println("Linhas CSI bruto (pacotes): " + pacotesBrutos);
    rel.println("CSI bruto: " + caminhoBruto);
    rel.println("Indices I/Q nao equivalem necessariamente a subportadoras validas.");
    rel.println("Pacotes CSI validos durante sessao: " + (validos-validosInicio));
    rel.println("Pacotes CSI invalidos durante sessao: " + (invalidos-invalidosInicio));
    rel.println("CSV: " + pastaRegistros + "/CSV/" + idSessao + ".csv");
    rel.println("MP4: " + caminhoVideo);
    rel.println("MP4 bytes: " + bytesVideo);
    rel.println("FFmpeg exit code: " + codigoVideo);
    rel.println("Estado video: " + estadoVideo);
    rel.println("Erro video: " + erroVideo);
    rel.println("Log FFmpeg: " + caminhoLogFFmpeg);
    rel.println("Notas: fase bruta, nao representa distancia; mapeamento artistico nao representa direcao fisica.");
    rel.flush(); rel.close();
    avisoLog = "Sessao salva: " + idSessao + " | " + estadoVideo;
    println("FABX SESSAO FIM: " + idSessao + " | " + registrosLog + " CSV resumo | " + pacotesBrutos + " CSI bruto | " + estadoVideo);
  } catch (Exception e) {
    avisoLog = "CSV salvo; ERRO relatorio: " + e.getMessage();
    println(avisoLog);
  }
}

synchronized void dispose() {
  if (gravando) pararGravacao();
  if (porta!=null) porta.stop();
}
