#include <arduinoFFT.h>
// =====================================================
// SF Autocorrelation with Mean Subtraction
// =====================================================
const int SAMPLE_RATE = 22050;
const int FFT_SIZE = 512;

float vReal[FFT_SIZE];
float vImag[FFT_SIZE];
ArduinoFFT<float> FFT = ArduinoFFT<float>(vReal, vImag, FFT_SIZE, SAMPLE_RATE, true);
int sampleIndex = 0;

// =====================================================
// Spectral Flux
// =====================================================
const int SPECTRUM_SIZE = FFT_SIZE / 2;
float previousSpectrum[SPECTRUM_SIZE];
bool firstFrame = true;

// =====================================================
// 動的閾値
// =====================================================
const float FRAME_INTERVAL = (float)FFT_SIZE / SAMPLE_RATE;

const float AVERAGE_TAU = 0.5;
const float AVERAGE_ALPHA = FRAME_INTERVAL / (AVERAGE_TAU + FRAME_INTERVAL);
const float THRESHOLD_FACTOR = 1.8;
float averageFlux = 0.0;

// =====================================================
// Onset
// =====================================================
bool aboveThreshold = false;
const unsigned long REFRACTORY_TIME = 200;
unsigned long lastOnsetTime = 0;

// =====================================================
// LED
// =====================================================
const unsigned long LED_ON_TIME = 20;
unsigned long ledOnTime = 0;
bool ledIsOn = false;

// =====================================================
// SF自己相関
// =====================================================
// 約8秒分
// 344 × 23.22 ms ≒ 8.0 s
const int SF_BUFFER_SIZE = 344;
const int MIN_CORRELATION_SAMPLES = 80;

// メモリ節約のためfloat
float sfBuffer[SF_BUFFER_SIZE];

int sfWriteIndex = 0;
int sfDataCount = 0;

// -----------------------------------------------------
// BPM探索範囲:
// 200 BPM = 300 ms
//  60 BPM = 1000 ms
//
// 1 frame = 23.22 ms
// → lag ≒ 13～43
// -----------------------------------------------------
const int MIN_LAG = 14;  // 約185 BPM
const int MAX_LAG = 29;  // 約89 BPM

float correlation[MAX_LAG + 1];

// -----------------------------------------------------
// 推定結果
// -----------------------------------------------------
int dominantLag = 0;
float correlationIOI = 0.0;
float correlationBPM = 0.0;

// =====================================================
// Serial返送
// =====================================================
// Dデータは n * FFT に1回
const int REPORT_INTERVAL = 1;
int reportCounter = 0;

// 相関計算・転送は2秒ごと
const unsigned long CORRELATION_INTERVAL = 2000;
unsigned long lastCorrelationTime = millis();

// =====================================================
// 無受信時の自動リセット
// =====================================================
// 2s データが来なければ再生停止とみなす
const unsigned long SERIAL_TIMEOUT = 2000;
unsigned long lastReceiveTime = 0;

// 一度でも受信を開始したか
bool receiving = false;

// =====================================================
// LED更新
// =====================================================
void updateLED() {
  if (ledIsOn && millis() - ledOnTime >= LED_ON_TIME) {
    digitalWrite(LED_BUILTIN, LOW);
    ledIsOn = false;
  }
}

// =====================================================
// 相関処理タイミング
// =====================================================
void updateCorrelation() {
  if (!receiving) {
    return;
  }

  if (millis() - lastCorrelationTime >= CORRELATION_INTERVAL) {
    lastCorrelationTime = millis();
    // 推定に十分なデータが蓄積するまでは相関計算しない
    if (sfDataCount < MIN_CORRELATION_SAMPLES) {
      return;
    }
    calculateCorrelation();
    sendCorrelation();
  }
}

// =====================================================
// setup()
// =====================================================
void setup() {
  Serial.begin(230400);

  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);

  // 前スペクトル
  for (int k = 0; k < SPECTRUM_SIZE; k++) {
    previousSpectrum[k] = 0.0;
  }
  // SF buffer
  for (int i = 0; i < SF_BUFFER_SIZE; i++) {
    sfBuffer[i] = 0.0;
  }
  // correlation
  for (int lag = 0; lag <= MAX_LAG; lag++) {
    correlation[lag] = 0.0;
  }
}

// =====================================================
// loop()
// =====================================================
void loop() {
  updateLED();
  // =================================================
  // 一定時間データが来なかった
  //
  // → Processingの再生停止と判断
  // → Arduinoの解析状態を初期化
  // =================================================
  if (receiving && millis() - lastReceiveTime >= SERIAL_TIMEOUT) {
    resetAnalysisState();
    // 一度だけresetするためfalseへ
    receiving = false;
  }
  updateCorrelation();

  while (Serial.available() > 0) {
    // 連続受信中にも実行
    updateLED();
    updateCorrelation();

    // -------------------------------------------------
    // 4 bit × 2 sample受信
    // -------------------------------------------------
    int receivedByte = Serial.read();
    lastReceiveTime = millis();
    receiving = true;

    int sample1 = (receivedByte >> 4) & 0x0F;
    int sample2 = receivedByte & 0x0F;

    if (sample1 >= 8) {
      sample1 -= 16;
    }
    if (sample2 >= 8) {
      sample2 -= 16;
    }
    addSample(sample1);
    addSample(sample2);
  }
}

// =====================================================
// FFT bufferへ追加
// =====================================================
void addSample(int sample) {
  vReal[sampleIndex] = (float)sample;
  vImag[sampleIndex] = 0.0;

  sampleIndex++;

  if (sampleIndex >= FFT_SIZE) {
    processFFT();
    sampleIndex = 0;
  }
}

// =====================================================
// FFT / SF / Onset
// =====================================================
void processFFT() {
  // -------------------------------------------------
  // DC除去
  // -------------------------------------------------
  float mean = 0.0;

  for (int i = 0; i < FFT_SIZE; i++) {
    mean += vReal[i];
  }
  mean /= FFT_SIZE;
  for (int i = 0; i < FFT_SIZE; i++) {
    vReal[i] -= mean;
  }

  // -------------------------------------------------
  // FFT
  // -------------------------------------------------
  FFT.windowing(FFTWindow::Hann, FFTDirection::Forward);
  FFT.compute(FFTDirection::Forward);
  FFT.complexToMagnitude();

  // -------------------------------------------------
  // 全帯域Spectral Flux
  // -------------------------------------------------
  float spectralFlux = 0.0;

  for (int k = 1; k < SPECTRUM_SIZE; k++) {
    float currentSpectrum = vReal[k];
    float diff = currentSpectrum - previousSpectrum[k];

    if (diff > 0.0) {
      spectralFlux += diff;
    }
    previousSpectrum[k] = currentSpectrum;
  }

  // -------------------------------------------------
  // 最初のフレームは比較対象なし
  // -------------------------------------------------
  if (firstFrame) {
    firstFrame = false;
    return;
  }

  // 動的閾値用のIIR平均を更新
  averageFlux = averageFlux + AVERAGE_ALPHA * (spectralFlux - averageFlux);

  // IIR平均からの偏差を計算
  float residualFlux = spectralFlux - averageFlux;

  // 偏差を自己相関用バッファに保存
  addSpectralFlux(residualFlux);

// Onset判定用の閾値
float threshold = THRESHOLD_FACTOR * averageFlux; 

  // // -------------------------------------------------
  // // SFを自己相関用bufferへ
  // // -------------------------------------------------
  // addSpectralFlux((float)spectralFlux);

  // // -------------------------------------------------
  // // 動的閾値
  // // -------------------------------------------------
  // averageFlux = averageFlux + AVERAGE_ALPHA * (spectralFlux - averageFlux);
  // float threshold = THRESHOLD_FACTOR * averageFlux;

  // -------------------------------------------------
  // Onset判定
  // -------------------------------------------------
  int onset = 0;
  unsigned long now = millis();

  bool risingEdge = !aboveThreshold && spectralFlux > threshold;

  // リフラクトリ期間中も閾値超過状態を更新する
  aboveThreshold = (spectralFlux > threshold);

  if (risingEdge && now - lastOnsetTime >= REFRACTORY_TIME) {
    onset = 1;
    lastOnsetTime = now;

    digitalWrite(LED_BUILTIN, HIGH);
    ledOnTime = now;
    ledIsOn = true;
  }

  // -------------------------------------------------
  // 通常データ
  //
  // D,SF,threshold,onset,BPM
  // -------------------------------------------------
  reportCounter++;
  if (reportCounter >= REPORT_INTERVAL || onset == 1) {
    Serial.print("D,");
    Serial.print(spectralFlux, 1);
    Serial.print(',');
    Serial.print(threshold, 1);
    Serial.print(',');
    Serial.print(onset);
    Serial.print(',');
    Serial.println(correlationBPM, 1);
    reportCounter = 0;
  }
}

// =====================================================
// SFリングバッファへ追加
// =====================================================
void addSpectralFlux(float spectralFlux) {
  sfBuffer[sfWriteIndex] = spectralFlux;
  sfWriteIndex++;

  if (sfWriteIndex >= SF_BUFFER_SIZE) {
    sfWriteIndex = 0;
  }

  if (sfDataCount < SF_BUFFER_SIZE) {
    sfDataCount++;
  }
}

// =====================================================
// SFを古い順に取得
//
// offset=0 : 最古
// =====================================================
float getSpectralFlux(int offset) {
  int start = sfWriteIndex - sfDataCount;

  if (start < 0) {
    start += SF_BUFFER_SIZE;
  }

  int index = (start + offset) % SF_BUFFER_SIZE;
  return sfBuffer[index];
}

// =====================================================
// SF自己相関
// =====================================================
void calculateCorrelation() {
  // 最大ラグに対して積和演算が成立するサンプル数を確認
  if (sfDataCount < MAX_LAG) {
    return;
  }

  // ================================================
  // 自己相関
  // ================================================
  // 最大値を見つける処理等において，「これまでに現れたどの数値よりも
  // 確実に小さい初期値」として仮の最小値を設定
  float bestValue = -1.0e30;
  int bestLag = 0;

  for (int lag = MIN_LAG; lag <= MAX_LAG; lag++) {
    float sum = 0.0;

    for (int n = lag; n < sfDataCount; n++) {
      // float x1 = getSpectralFlux(n) - mean;
      // float x2 = getSpectralFlux(n - lag) - mean;
      float x1 = getSpectralFlux(n);
      float x2 = getSpectralFlux(n - lag);
      sum += x1 * x2;
    }

    int count = sfDataCount - lag;
    float value = (float)(sum / count);
    correlation[lag] = value;

    if (value > bestValue) {
      bestValue = value;
      bestLag = lag;
    }
  }

  if (bestLag > 0 && bestValue > 0.0f) {  // 正の相関ピークのときだけ処理する
    dominantLag = bestLag;
    correlationIOI = dominantLag * FRAME_INTERVAL * 1000.0f;  // ピーク相関位置
    correlationBPM = 60000.0f / correlationIOI;               // BPM 計算
  } else {
    dominantLag = 0;
    correlationIOI = 0.0f;
    correlationBPM = 0.0f;
  }
}

// =====================================================
// 相関配列をProcessingへ
//
// C,dominantLag,correlationIOI,correlationBPM,corr13,...,corr43
// =====================================================
void sendCorrelation() {
  Serial.print("C,");
  Serial.print(dominantLag);

  Serial.print(',');
  Serial.print(correlationIOI, 1);

  Serial.print(',');
  Serial.print(correlationBPM, 1);

  for (int lag = MIN_LAG; lag <= MAX_LAG; lag++) {
    Serial.print(',');
    Serial.print(correlation[lag], 2);
  }
  Serial.println();
}

void resetAnalysisState() {
  // =================================================
  // FFT入力状態
  // =================================================
  sampleIndex = 0;

  for (int i = 0; i < FFT_SIZE; i++) {
    vReal[i] = 0.0;
    vImag[i] = 0.0;
  }

  // =================================================
  // Spectral Flux
  // =================================================
  for (int k = 0; k < SPECTRUM_SIZE; k++) {
    previousSpectrum[k] = 0.0;
  }

  // 次のFFTを「最初のフレーム」とする
  firstFrame = true;

  // =================================================
  // 動的閾値
  // =================================================
  averageFlux = 0.0;

  // =================================================
  // Onset
  // =================================================
  aboveThreshold = false;
  lastOnsetTime = 0;

  // =================================================
  // SF自己相関buffer
  // =================================================
  for (int i = 0; i < SF_BUFFER_SIZE; i++) {
    sfBuffer[i] = 0.0;
  }
  sfWriteIndex = 0;
  sfDataCount = 0;

  // =================================================
  // 自己相関
  // =================================================
  for (int lag = 0; lag <= MAX_LAG; lag++) {
    correlation[lag] = 0.0;
  }

  dominantLag = 0;
  correlationIOI = 0.0;
  correlationBPM = 0.0;

  // =================================================
  // Serial返送関連
  // =================================================
  reportCounter = 0;

  // 次の曲の開始直後に相関計算が走らないようにする
  lastCorrelationTime = millis();

  // =================================================
  // LED
  // =================================================
  digitalWrite(LED_BUILTIN, LOW);
  ledIsOn = false;
}