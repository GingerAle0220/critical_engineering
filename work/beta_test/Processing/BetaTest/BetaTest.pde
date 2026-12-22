import ddf.minim.*;
import processing.serial.*;
import java.util.concurrent.ArrayBlockingQueue;

// =====================================================
// Spectral Flux Autocorrelation w/ Filterd Average Subtraction (Reset導入) 版
// + 放物線補間 + 相関の時間平滑化（CE25G1113 の工夫）
// =====================================================
// インスタンス
Minim minim;
AudioPlayer player;
Serial port;
LowPassFilter lowPass;
DownSampler downSampler;
BitCrusher bitCrusher;
// =====================================================
// サウンドファイル
// =====================================================
String soundFile =
//"/Users/hirookahana/Documents/Processing/CE_Files/Sounds/StratoS.wav";
//"/Users/hirookahana/Documents/Processing/CE_Files/Sounds/northside-drive.wav";
//"/Users/hirookahana/Documents/Processing/CE_Files/Sounds/techno-trance.wav";
//"/Users/hirookahana/Documents/Processing/CE_Files/Sounds/Pattern1.wav";
//"/Users/hirookahana/Documents/Processing/CE_Files/Sounds/Pattern2.wav";
//"/Users/hirookahana/Documents/Processing/CE_Files/Sounds/Pattern3.wav";
//"/Users/hirookahana/クリティカルエンジニアリング/13週/work/beta_test/sounds/change_up.wav";
"/Users/hirookahana/クリティカルエンジニアリング/13週/work/beta_test/sounds/change_down.wav";
// =====================================================
final int BAUD_RATE = 230400;
final int BUFFER_SIZE = 1024;

// Down Sampling factor (44.1 kHz → 22.05 kHz)
final int DOWNSAMPLE_FACTOR = 2;

// Bit Crusher
final int BIT_DEPTH = 4;

float inputSampleRate;
float outputSampleRate;

// TX queue
final int TX_QUEUE_SIZE = 2000;
ArrayBlockingQueue<Byte> txQueue =
  new ArrayBlockingQueue<Byte>(TX_QUEUE_SIZE);

// =====================================================
// 統計情報
// =====================================================
long soundSamples = 0;
long generatedSamples = 0; // DS後に生成された4 bit sample数
long transmittedSamples = 0;  // transmitted audio samples
long transmittedBytes = 0; // UARTへ送信したbyte数
long droppedSamples = 0;   // queue overflowにより破棄されたsample数

// ============================================================
// 4 bit sample packing
// ============================================================
int pendingNibble = 0;
boolean packingPending = false;

// ============================================================
// Serial送信スレッド
// ============================================================
volatile boolean running = true;
Thread serialThread;

// =====================================================
// Arduinoから受信するDetection data
//
// D -> SF,threshold,onset,BPM
// C -> dominantLag,IOI,BPM,baselineBPM,相関配列
// =====================================================
float spectralFlux = 0.0;
float threshold = 0.0;
int onset = 0;

// =====================================================
// Spectral Flux表示履歴
// =====================================================
final int DISPLAY_POINTS = 300;
float[] fluxHistory = new float[DISPLAY_POINTS];
float[] thresholdHistory = new float[DISPLAY_POINTS];
boolean[] onsetHistory = new boolean[DISPLAY_POINTS];
int displayIndex = 0;
float fluxDisplayMax = 1.0;

// =====================================================
// BPM表示履歴
// =====================================================
final int BPM_HISTORY_SIZE = 150;
float[] bpmHistory = new float[BPM_HISTORY_SIZE];
int bpmIndex = 0;
float[] baselineHistory = new float[BPM_HISTORY_SIZE];

// =====================================================
// SF Correlation
// =====================================================
final int MIN_LAG = 15;
final int MAX_LAG = 29;

final int CORRELATION_SIZE = MAX_LAG - MIN_LAG + 1;

// 相関配列
float[] receivedCorrelation = new float[CORRELATION_SIZE];


// 1 FFT frame
final float FRAME_INTERVAL = 512.0 / 22050.0;

// 相関最大となる位置
int dominantLag = 0;
float correlationIOI = 0.0;
float correlationBPM = 0.0;

// 比較用：従来方式（整数ラグ・平滑化なし）のBPM
float baselineBPM = 0.0;

// =====================================================
// 実験用CSV記録（スケッチの logs/ に保存）
// =====================================================
final boolean LOG_ENABLED = true;
PrintWriter onsetLog;   // 拍（オンセット）を検出した時刻
PrintWriter bpmLog;     // 約2秒ごとのBPM推定値
PrintWriter betaLog;    // β別のBPM推定値（実験用）
int receivedFrames = 0; // 受信したD行の数（= 解析されたFFTフレーム数）

// =====================================================
// 状態
// =====================================================
boolean playing = false;

// =====================================================
// setup()
// =====================================================
void setup() {
  size(1200, 850);
  pixelDensity(2);

  // -------------------------------------------------
  // Serial port
  // -------------------------------------------------
  String[] ports = Serial.list();
  println("=== Serial ports ===");
  for (int i = 0; i < ports.length; i++) {
    println( i + ": " + ports[i]);
  }

  // 環境に合わせて変更
  // Arduinoらしいポート（usbmodem / usbserial）を自動選択．
  // 見つからなければ従来どおり2番を使う
  int portIndex = 2;
  for (int i = 0; i < ports.length; i++) {
    if (ports[i].contains("usbmodem") || ports[i].contains("usbserial")) {
      portIndex = i;
      break;
    }
  }

  if (portIndex >= ports.length) {
    println("Serial port not found.");
    exit();
    return;
  }

  println("Connecting to: " + ports[portIndex]);
  port = new Serial(this, ports[portIndex], BAUD_RATE);

  // Arduino起動待ち
  delay(2000);
  port.clear();
  port.bufferUntil('\n');

  // -------------------------------------------------
  // Sound file
  // -------------------------------------------------
  minim = new Minim(this);
  player = minim.loadFile(soundFile, BUFFER_SIZE);

  if (player == null) {
    println("Cannot load sound file.");
    exit();
    return;
  }

  inputSampleRate = player.sampleRate();

  println("Input sample rate = " + inputSampleRate);
  outputSampleRate = inputSampleRate / (float)DOWNSAMPLE_FACTOR;
  println("Output sample rate = " + outputSampleRate);
  if (abs(outputSampleRate - 22050) > 0) {
    println("Unsupported sample rate: " + inputSampleRate);
    exit();
    return;
  }
  // 新しいナイキスト周波数
  float nyquist = outputSampleRate / 2.0;
  // 簡易アンチエイリアシング用LPF
  float cutoffFreq = 0.8 * nyquist;

  lowPass = new LowPassFilter(cutoffFreq, inputSampleRate);
  downSampler = new DownSampler(DOWNSAMPLE_FACTOR);
  bitCrusher = new BitCrusher(BIT_DEPTH);

  // -------------------------------------------------
  // AudioListener
  // -------------------------------------------------
  player.addListener(new MyAudioListener());

  // ----------------------------------------------------------
  // Serial送信スレッド
  // ----------------------------------------------------------
  serialThread = new Thread(new Runnable() {
    public void run() {
      serialSendLoop();
    }
  }
  );
  serialThread.start();

  pendingNibble = 0;
  packingPending = false;

  // -------------------------------------------------
  // 再生
  // -------------------------------------------------
  resetDisplay();
  openLogs();

  player.play();
  playing = true;
}

// =====================================================
// draw()
// =====================================================
void draw() {
  background(255);

  // -------------------------------------------------
  // タイトル
  // -------------------------------------------------
  fill(0);
  textSize(22);
  text("SF Autocorrelation w/ Interpolation & Smoothing - BPM Estimation", 30, 35);

  textSize(16);
  text("22.05 kHz / 4 bit / FFT_SIZE = 512", 30, 60);

  // -------------------------------------------------
  // ① Spectral Flux
  // -------------------------------------------------
  drawFluxGraph(60, 100, 1080, 240);

  // -------------------------------------------------
  // ② Autocorrelation
  // -------------------------------------------------
  drawCorrelation(60, 390, 650, 260);

  // -------------------------------------------------
  // ③ BPM history
  // -------------------------------------------------
  drawBPMHistory(760, 390, 380, 260);

  // -------------------------------------------------
  // 現在値
  // -------------------------------------------------
  fill(0);
  textSize(18);
  text("Dominant lag : " + dominantLag + " frames", 60, 700);
  text("Period : " + nf(correlationIOI, 0, 1) + " ms", 60, 725);

  textSize(30);
  text("Estimated BPM : " + nf(correlationBPM, 0, 1), 60, 775);

  textSize(16);
  fill(120);
  text("Baseline BPM (integer lag, no smoothing) : " + nf(baselineBPM, 0, 1), 60, 805);
  fill(0);

  // -------------------------------------------------
  // 通信状態
  // -------------------------------------------------
  textSize(13);
  text("TX queue: " + txQueue.size(), 760, 700);
  text("Generated samples: " + generatedSamples, 760, 725);
  text("Transmitted bytes: " + transmittedBytes, 760, 750);
  text("Dropped samples: " + droppedSamples, 760, 775);
  text("Transmitted samples: " + transmittedSamples, 760, 800);
  
  //test
  text("Serial thread alive: " +
     (serialThread != null && serialThread.isAlive()),
     980, 700);
  text("Running: " + running, 980, 725);

  // -------------------------------------------------
  // 再生終了
  // -------------------------------------------------
  if (playing && !player.isPlaying() &&
    player.position() >= player.length() - 20) {
    playing = false;
  }
}

// =====================================================
// ArduinoからのSerial受信
// =====================================================
void serialEvent(Serial p) {
  String line = p.readStringUntil('\n');
  if (line == null) {
    return;
  }

  line = trim(line);
  if (line.length() == 0) {
    return;
  }

  String[] values = split(line, ',');
  if (values.length < 2) {
    return;
  }

  // =================================================
  // D = Detection data
  //
  // D,SF,threshold,onset,BPM
  // =================================================
  if (values[0].equals("D")) {
    if (values.length != 5) {
      return;
    }

    receivedFrames++;

    try {
      spectralFlux = Float.parseFloat(values[1]);
      threshold = Float.parseFloat(values[2]);
      onset = Integer.parseInt(values[3]);
      correlationBPM = Float.parseFloat(values[4]);

      if (onset == 1) {
        logOnset();
      }

      // SFグラフの縦軸スケール更新
      float currentMax = max(spectralFlux, threshold);

      if (currentMax > fluxDisplayMax) {
        fluxDisplayMax = currentMax;
      }

      fluxDisplayMax *= 0.999;

      if (fluxDisplayMax < 1.0) {
        fluxDisplayMax = 1.0;
      }

      // ---------------------------------------------
      // SF履歴
      // ---------------------------------------------
      fluxHistory[displayIndex] = spectralFlux;
      thresholdHistory[displayIndex] = threshold;
      onsetHistory[displayIndex] = (onset == 1);
      displayIndex = (displayIndex + 1) % DISPLAY_POINTS;

      // ---------------------------------------------
      // BPM履歴
      // ---------------------------------------------
      bpmHistory[bpmIndex] = correlationBPM;
      baselineHistory[bpmIndex] = baselineBPM;
      bpmIndex = (bpmIndex + 1) % BPM_HISTORY_SIZE;
    }
    catch (NumberFormatException e) {
      println("D parse error: " + line);
    }
  }

  // =================================================
  // B = β別のBPM（実験用）
  // =================================================
  else if (values[0].equals("B")) {
    if (values.length == 10 && betaLog != null) {
      String[] bpms = subset(values, 1);
      betaLog.println(nf(analyzedTime(), 0, 4) + "," + nf(player.position() / 1000.0, 0, 3) + "," + join(bpms, ","));
      betaLog.flush();
    }
  }

  // =================================================
  // C = SF correlation
  //
  // C,dominantLag,correlationIOI,correlationBPM,
  //   baselineBPM,corr15,corr16,...corr29
  // =================================================
  else if (values[0].equals("C")) {
    if (values.length != CORRELATION_SIZE + 5) {
      println("Correlation size error: " + values.length);
      return;
    }
    try {
      // Arduinoで計算された結果をそのまま受信
      int receivedLag = Integer.parseInt(values[1]);
      float receivedIOI = Float.parseFloat(values[2]);
      float receivedBPM = Float.parseFloat(values[3]);
      float receivedBaseline = Float.parseFloat(values[4]);
      
      for (int i = 0; i < CORRELATION_SIZE; i++) {
        receivedCorrelation[i] = Float.parseFloat(values[i + 5]);
      }

      // dominantLagの範囲チェック
      if (receivedLag != 0 &&
        (receivedLag < MIN_LAG || receivedLag > MAX_LAG)) {
        println("Invalid dominant lag: " + receivedLag);
        return;
      }
      // 正常に受信できた場合だけ表示データを更新
      dominantLag = receivedLag;
      correlationIOI = receivedIOI;
      correlationBPM = receivedBPM;
      baselineBPM = receivedBaseline;
      logBPM();
    }
    catch (NumberFormatException e) {
      println("C parse error: " + line);
    }
  }
}

// =====================================================
// Spectral Flux graph
// =====================================================
void drawFluxGraph(float x, float y, float w, float h) {
  // -------------------------------------------------
  // 枠
  // -------------------------------------------------
  stroke(0);
  strokeWeight(1);
  noFill();
  rect(x, y, w, h);

  // -------------------------------------------------
  // Spectral Flux
  // -------------------------------------------------
  strokeWeight(1);
  noFill();
  beginShape();
  for (int i = 0; i < DISPLAY_POINTS; i++) {
    int index = (displayIndex + i) % DISPLAY_POINTS;
    float px = x + i * w / (DISPLAY_POINTS - 1);
    float value = fluxHistory[index] / fluxDisplayMax;
    value = constrain(value, 0, 1);

    float py = y + h - value * h;
    vertex(px, py);
  }
  endShape();

  // -------------------------------------------------
  // Threshold
  // -------------------------------------------------
  stroke(0, 0, 255); // 青色
  strokeWeight(1);
  beginShape();
  for (int i = 0; i < DISPLAY_POINTS; i++) {
    int index = (displayIndex + i) % DISPLAY_POINTS;

    float px = x + i * w / (DISPLAY_POINTS - 1);

    float value = thresholdHistory[index] / fluxDisplayMax;
    value = constrain(value, 0, 1);

    float py = y + h - value * h;
    vertex(px, py);
  }
  endShape();

  // -------------------------------------------------
  // Onset縦線
  // -------------------------------------------------
  stroke(255, 0, 0); // 赤色
  strokeWeight(1);

  for (int i = 0; i < DISPLAY_POINTS; i++) {
    int index = (displayIndex + i) % DISPLAY_POINTS;

    if (onsetHistory[index]) {
      float px = x + i * w / (DISPLAY_POINTS - 1);
      line(px, y, px, y + h);
    }
  }

  // -------------------------------------------------
  // ラベル
  // -------------------------------------------------
  fill(0);
  noStroke();
  textSize(15);

  text("Spectral Flux / ", x, y - 10);
  fill(0, 0, 255);
  text("Threshold / ", x+92, y-10);
  fill(255, 0, 0);
  text("Onset", x+166, y -10); 
}

///=====================================================
// drawCorrelation
// =====================================================
void drawCorrelation(float x, float y, float w, float h) {
  // 枠
  stroke(0);
  strokeWeight(1);
  noFill();
  rect(x, y, w, h);

  // 最大値
  float maxValue = Float.NEGATIVE_INFINITY;
  // 最小値
  float minValue = Float.POSITIVE_INFINITY;

  for (int i = 0; i < CORRELATION_SIZE; i++) {
    /////////////////////////////////
    maxValue = max(maxValue, receivedCorrelation[i]);
    minValue = min(minValue, receivedCorrelation[i]);
    /////////////////////////////////
  }
  // 値がすべて同一の場合の対策
  if (maxValue - minValue < 0.000001) {
    maxValue += 1.0;
    minValue -= 1.0;
  }

  // 相関値0の基準線
  if (minValue < 0 && maxValue > 0) {
    float yZero = map(0, minValue, maxValue, y + h, y);

    stroke(160);
    strokeWeight(1);
    line(x, yZero, x + w, yZero);
  }
  
  // -------------------------------------------------
  // 相関を線グラフ表示
  // -------------------------------------------------
  noFill();
  strokeWeight(1);

  beginShape();
  for (int i = 0; i < CORRELATION_SIZE; i++) {
    float px = map(i, 0, CORRELATION_SIZE - 1, x + w, x);
    /////////////////////
    float py = map(receivedCorrelation[i], minValue, maxValue, y + h, y);
    ////////////////////
    vertex(px, py);
  }
  endShape();

  // -------------------------------------------------
  // dominant lag
  // -------------------------------------------------
  // 補間後の小数ラグの位置に線を引く
  float refinedLag = correlationIOI / (FRAME_INTERVAL * 1000.0);
  if (refinedLag >= MIN_LAG && refinedLag <= MAX_LAG) {
    float dx = map(refinedLag, MIN_LAG, MAX_LAG, x + w, x);

    stroke(255, 0, 0);
    strokeWeight(2);
    line(dx, y, dx, y + h);
  }

  // -------------------------------------------------
  // ラベル
  // -------------------------------------------------
  fill(0);
  noStroke();
  textSize(15);
  text("Spectral Flux Autocorrelation (smoothed, normalized)", x, y - 10);

  textSize(12);
  text("89 BPM", x, y + h + 18);
  text("172 BPM", x + w - 42, y + h + 18);
}

// =====================================================
// BPM history
// =====================================================
void drawBPMHistory(float x, float y, float w, float h) {
  stroke(0);
  strokeWeight(1);
  noFill();

  rect(x, y, w, h);

  // -------------------------------------------------
  // 60～200 BPMで表示
  // -------------------------------------------------
  noFill();
  beginShape();
  for (int i = 0; i < BPM_HISTORY_SIZE; i++) {
    int index = (bpmIndex + i) % BPM_HISTORY_SIZE;
    float bpm = bpmHistory[index];
    float px = x + i * w / (BPM_HISTORY_SIZE - 1);
    float py = map(bpm, 60, 200, y + h, y);
    py = constrain(py, y, y + h);
    stroke(255, 0, 0);
    vertex(px, py);
  }
  endShape();

  // -------------------------------------------------
  // 従来方式（灰色）．0は未推定なので描かない
  // -------------------------------------------------
  stroke(150);
  noFill();
  beginShape();
  for (int i = 0; i < BPM_HISTORY_SIZE; i++) {
    int index = (bpmIndex + i) % BPM_HISTORY_SIZE;
    float bpm = baselineHistory[index];
    if (bpm <= 0) {
      continue;
    }
    float px = x + i * w / (BPM_HISTORY_SIZE - 1);
    float py = map(bpm, 60, 200, y + h, y);
    vertex(px, constrain(py, y, y + h));
  }
  endShape();

  // -------------------------------------------------
  // 120 BPMの参考線
  // -------------------------------------------------
  stroke(0, 255, 0);
  float y120 = map(120, 60, 200, y + h, y);
  line(x, y120, x + w, y120);

  // -------------------------------------------------
  // ラベル
  // -------------------------------------------------
  fill(0);
  noStroke();
  textSize(15);
  text("Estimated BPM History (red: proposed / gray: baseline)", x, y - 10);

  textSize(12);
  text("200", x - 25, y + 5);
  text("120", x - 25, y120 + 5);
  text("60", x - 18, y + h + 5);
}

// ============================================================
// CSV記録
// ============================================================
void openLogs() {
  if (!LOG_ENABLED) {
    return;
  }
  String track = new java.io.File(soundFile).getName().replaceAll("\\.wav$", "");
  String stamp = year() + nf(month(), 2) + nf(day(), 2) + "-" +
    nf(hour(), 2) + nf(minute(), 2) + nf(second(), 2);
  String prefix = sketchPath("logs/" + track + "_" + stamp);

  receivedFrames = 0;
  onsetLog = createWriter(prefix + "_onsets.csv");
  onsetLog.println("time_s,position_s,bpm,baseline_bpm");
  betaLog = createWriter(prefix + "_beta.csv");
  betaLog.println("time_s,position_s,b0.0,b0.1,b0.2,b0.3,b0.4,b0.5,b0.6,b0.7,b0.8");
  bpmLog = createWriter(prefix + "_bpm.csv");
  bpmLog.println("time_s,position_s,dominant_lag,ioi_ms,bpm,baseline_bpm");
}

// 解析済みフレームの中央の時刻（曲の先頭が0秒）．通信の遅れを含まない．
// 先頭フレームはD行を返さないので，n番目のD行の中央は (n + 0.5) フレーム
float analyzedTime() {
  return (receivedFrames + 0.5) * FRAME_INTERVAL;
}

void logOnset() {
  if (onsetLog == null) {
    return;
  }
  onsetLog.println(nf(analyzedTime(), 0, 4) + "," + nf(player.position() / 1000.0, 0, 3) + "," +
    correlationBPM + "," + baselineBPM);
  onsetLog.flush();
}

void logBPM() {
  if (bpmLog == null) {
    return;
  }
  bpmLog.println(nf(analyzedTime(), 0, 4) + "," + nf(player.position() / 1000.0, 0, 3) + "," +
    dominantLag + "," + correlationIOI + "," + correlationBPM + "," + baselineBPM);
  bpmLog.flush();
}

// ============================================================
// Reset Display
// ============================================================
void resetDisplay() {
  // SF表示
  for (int i = 0; i < DISPLAY_POINTS; i++) {
    fluxHistory[i] = 0.0;
    thresholdHistory[i] = 0.0;
    onsetHistory[i] = false;
  }

  displayIndex = 0;

  spectralFlux = 0.0;
  threshold = 0.0;
  onset = 0;

  // 相関表示
  for (int i = 0; i < CORRELATION_SIZE; i++) {
    receivedCorrelation[i] = 0.0;
  }

  dominantLag = 0;
  correlationIOI = 0.0;
  correlationBPM = 0.0;
  baselineBPM = 0.0;

  // BPM履歴
  for (int i = 0; i < BPM_HISTORY_SIZE; i++) {
    bpmHistory[i] = 0.0;
    baselineHistory[i] = 0.0;
  }

  bpmIndex = 0;

  // 表示スケールも初期化
  fluxDisplayMax = 1.0;
}

// ============================================================
// Serial送信処理
// ============================================================
void serialSendLoop() {
  while (running) {
    try {
      Byte value = txQueue.take();

      port.write(value & 0xFF);
      transmittedSamples += 2;
      transmittedBytes++;
    }
    catch (InterruptedException e) {
      Thread.currentThread().interrupt();
      return;
    }
    catch (RuntimeException e) {
      println("Serial send error: " + e);
      running = false;
      return;
    }
  }
}

// =====================================================
// 1 audio sampleを処理
// =====================================================
void processSample(float sample) {
  soundSamples++;

  // -------------------------------------------------
  // LPF
  // -------------------------------------------------
  float filtered = lowPass.process(sample);

  // -------------------------------------------------
  // 44.1 → 22.05 kHz
  // -------------------------------------------------
  boolean newSample = downSampler.process(filtered);
  if (!newSample) {
    return;
  }
  float downsampledSample = downSampler.getSample();

  // -------------------------------------------------
  // Bit Crusher
  // -------------------------------------------------
  int value = bitCrusher.process(downsampledSample);
  generatedSamples++;

  // -------------------------------------------------
  // 2 sample / byte
  // -------------------------------------------------
  if (!packingPending) {
    pendingNibble = value & 0x0F;
    packingPending = true;
  } else {
    int packed = (pendingNibble << 4) | (value & 0x0F);

    if (!txQueue.offer((byte)packed)) {
      // 1 packed byte contains 2 samples
      droppedSamples += 2;
    }
    packingPending = false;
  }
}

// =====================================================
// AudioListener
// =====================================================
class MyAudioListener
  implements AudioListener {
  // Streo
  public void samples(float[] sampL, float[] sampR) {
    if (player == null || !player.isPlaying()) {
      return;
    }
    for (int i = 0; i < sampL.length; i++) {
      float mono = 0.5 * ( sampL[i] + sampR[i]);
      processSample(mono);
    }
  }
  // Mono
  public void samples(float[] samp) {
    if (player == null || !player.isPlaying()) {
      return;
    }
    for (int i = 0; i < samp.length; i++) {
      processSample(samp[i]);
    }
  }
}

// =====================================================
// LPF
// =====================================================
class LowPassFilter {
  float alpha;
  float previous = 0.0;

  LowPassFilter(float cutoff, float sampleRate) {
    float ts = 1.0 / sampleRate;
    float tau = 1.0 / (TWO_PI * cutoff);
    alpha = ts / (tau + ts);
  }

  float process(float input) {
    previous = previous + alpha * (input - previous);
    return previous;
  }
  void reset() {
    previous = 0;
  }
}

// =====================================================
// DownSampler
// =====================================================
class DownSampler {
  int factor;
  int counter = 0;
  float lastSample = 0.0;

  DownSampler(int downsampleFactor) {
    factor = downsampleFactor;
  }

  boolean process(float input) {
    counter++;

    if (counter >= factor) {
      counter = 0;
      lastSample = input;
      return true;
    }
    return false;
  }

  float getSample() {
    return lastSample;
  }
  void reset() {
    counter = 0;
    lastSample = 0;
  }
}

// ============================================================
// Bit Crusher
// ============================================================
class BitCrusher {
  int bits;

  BitCrusher(int bitDepth) {
    bits = bitDepth;
  }

  int process(float input) {
    // -1 ～ +1
    input = constrain(input, -1.0, 1.0);

    int levels = (1 << bits) - 1;
    int minValue = -(1 << (bits - 1));
    int maxValue = (1 << (bits - 1)) - 1;

    int value = round((input + 1.0) * levels / 2.0) + minValue;
    return constrain(value, minValue, maxValue);
  }
}

// =====================================================
// 終了処理
// =====================================================
void stop() {
  running = false;
  packingPending = false;
  if (serialThread != null) {
    serialThread.interrupt();
    try {
      serialThread.join(300);
    }
    catch (InterruptedException e) {
      Thread.currentThread().interrupt();
    }
  }
  if (player != null) {
    player.close();
  }
  if (port != null) {
    port.stop();
  }
  if (onsetLog != null) {
    onsetLog.close();
  }
  if (bpmLog != null) {
    bpmLog.close();
  }
  if (betaLog != null) {
    betaLog.close();
  }
  if (minim != null) {
    minim.stop();
  }
  super.stop();
}
