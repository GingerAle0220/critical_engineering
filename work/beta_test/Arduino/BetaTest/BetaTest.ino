#include <arduinoFFT.h>
// =====================================================
// SF Autocorrelation with Mean Subtraction
// + 放物線補間 + 相関の時間平滑化（CE25G1113 の工夫）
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
// 172 BPM = 348 ms
//  89 BPM = 673 ms
// 上限ラグを下限ラグの2倍未満（29/15≒1.93）にして，
// ある周期とその2倍が同時に候補へ入らないようにする
//
// 1 frame = 23.22 ms
// → lag = 15～29
// -----------------------------------------------------
const int MIN_LAG = 15;  // 約172 BPM
const int MAX_LAG = 29;  // 約89 BPM

// -----------------------------------------------------
// 工夫：放物線補間 + 時間平滑化
// -----------------------------------------------------
// 放物線補間のため，探索ラグを前後に1つ広げて計算する
const int CORR_MIN_LAG = MIN_LAG - 1;  // 14
const int CORR_MAX_LAG = MAX_LAG + 1;  // 30

// 時間平滑化の係数．大きいほど過去を重く見る（要検証）
const float SMOOTH_BETA = 0.7;

float rawCorr[CORR_MAX_LAG + 1];      // 今回の窓だけの正規化相関
float correlation[CORR_MAX_LAG + 1];  // 平滑化後の相関（推定・表示に使う）
bool smoothedValid = false;           // 最初の1回は平均せずそのまま入れる
float baselineBPM = 0.0;              // 従来方式（整数ラグ・平滑化なし）の比較用

// -----------------------------------------------------
// 推定結果
// -----------------------------------------------------
int dominantLag = 0;
float correlationIOI = 0.0;
float correlationBPM = 0.0;

// -----------------------------------------------------
// 実験用：β=0.0～0.8 の9通りを同じ入力で同時に計算する
// -----------------------------------------------------
const int BETA_COUNT = 9;
float betaCorr[BETA_COUNT][MAX_LAG + 2];
float betaBPM[BETA_COUNT];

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
  for (int lag = 0; lag <= CORR_MAX_LAG; lag++) {
    correlation[lag] = 0.0;
    rawCorr[lag] = 0.0;
  }
  smoothedValid = false;
  baselineBPM = 0.0;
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
void updateBetaExperiment() {
  for (int b = 0; b < BETA_COUNT; b++) {
    float beta = 0.1f * b;
    for (int lag = CORR_MIN_LAG; lag <= CORR_MAX_LAG; lag++) {
      betaCorr[b][lag] = smoothedValid
        ? beta * betaCorr[b][lag] + (1.0f - beta) * rawCorr[lag]
        : rawCorr[lag];
    }
    int best = MIN_LAG;
    for (int lag = MIN_LAG + 1; lag <= MAX_LAG; lag++) {
      if (betaCorr[b][lag] > betaCorr[b][best]) {
        best = lag;
      }
    }
    float y1 = betaCorr[b][best - 1];
    float y2 = betaCorr[b][best];
    float y3 = betaCorr[b][best + 1];
    float denom = y1 - 2.0f * y2 + y3;
    float delta = 0.0;
    if (denom < -1.0e-6f) {
      delta = constrain(0.5f * (y1 - y3) / denom, -0.5f, 0.5f);
    }
    betaBPM[b] = (y2 > 0.0f) ? 60000.0f / ((best + delta) * FRAME_INTERVAL * 1000.0f) : 0.0f;
  }
}

void calculateCorrelation() {
  // 補間用に広げた最大ラグに対して積和が成立するサンプル数を確認
  if (sfDataCount < CORR_MAX_LAG + 1) {
    return;
  }

  // (1) 窓の平均パワー（ラグ0の自己相関）．正規化に使う
  float power = 0.0;
  for (int n = 0; n < sfDataCount; n++) {
    float x = getSpectralFlux(n);
    power += x * x;
  }
  power /= sfDataCount;
  if (power < 1.0e-6f) {  // ほぼ無音なら推定しない
    return;
  }

  // (2) 今回の窓の正規化自己相関と，従来方式の最大ラグ
  int rawBestLag = 0;
  float rawBestValue = -1.0e30;

  for (int lag = CORR_MIN_LAG; lag <= CORR_MAX_LAG; lag++) {
    float sum = 0.0;
    for (int n = lag; n < sfDataCount; n++) {
      sum += getSpectralFlux(n) * getSpectralFlux(n - lag);
    }
    float value = sum / (sfDataCount - lag) / power;
    rawCorr[lag] = value;

    if (lag >= MIN_LAG && lag <= MAX_LAG && value > rawBestValue) {
      rawBestValue = value;
      rawBestLag = lag;
    }
  }

  // 実験用（smoothedValid を更新する前に呼ぶ）
  updateBetaExperiment();

  // (3) 時間平滑化（指数平均）
  for (int lag = CORR_MIN_LAG; lag <= CORR_MAX_LAG; lag++) {
    if (smoothedValid) {
      correlation[lag] = SMOOTH_BETA * correlation[lag] + (1.0f - SMOOTH_BETA) * rawCorr[lag];
    } else {
      correlation[lag] = rawCorr[lag];
    }
  }
  smoothedValid = true;

  // (4) 平滑化後の相関で最大ラグを探す
  int bestLag = 0;
  float bestValue = -1.0e30;
  for (int lag = MIN_LAG; lag <= MAX_LAG; lag++) {
    if (correlation[lag] > bestValue) {
      bestValue = correlation[lag];
      bestLag = lag;
    }
  }

  // (5) 放物線補間で小数ラグを求める
  if (bestLag > 0 && bestValue > 0.0f) {
    float y1 = correlation[bestLag - 1];
    float y2 = correlation[bestLag];
    float y3 = correlation[bestLag + 1];
    float denom = y1 - 2.0f * y2 + y3;
    float delta = 0.0;
    if (denom < -1.0e-6f) {  // 山型（上に凸）のときだけ補間する
      delta = 0.5f * (y1 - y3) / denom;
      delta = constrain(delta, -0.5f, 0.5f);
    }
    dominantLag = bestLag;  // 整数のピーク位置（従来と同じ意味）
    correlationIOI = (bestLag + delta) * FRAME_INTERVAL * 1000.0f;
    correlationBPM = 60000.0f / correlationIOI;
  } else {
    dominantLag = 0;
    correlationIOI = 0.0f;
    correlationBPM = 0.0f;
  }

  // 比較用：従来方式（整数ラグ・平滑化なし）のBPM
  if (rawBestLag > 0 && rawBestValue > 0.0f) {
    baselineBPM = 60000.0f / (rawBestLag * FRAME_INTERVAL * 1000.0f);
  } else {
    baselineBPM = 0.0f;
  }
}

// =====================================================
// 相関配列をProcessingへ
//
// C,dominantLag,correlationIOI,correlationBPM,baselineBPM,corr15,...,corr29
// =====================================================
void sendCorrelation() {
  Serial.print("C,");
  Serial.print(dominantLag);

  Serial.print(',');
  Serial.print(correlationIOI, 1);

  Serial.print(',');
  Serial.print(correlationBPM, 1);

  // 比較用：従来方式のBPM
  Serial.print(',');
  Serial.print(baselineBPM, 1);

  // 正規化した相関なので小数3桁で送る
  for (int lag = MIN_LAG; lag <= MAX_LAG; lag++) {
    Serial.print(',');
    Serial.print(correlation[lag], 3);
  }
  Serial.println();

  // 実験用：B,β0.0のBPM,...,β0.8のBPM
  Serial.print("B");
  for (int b = 0; b < BETA_COUNT; b++) {
    Serial.print(',');
    Serial.print(betaBPM[b], 1);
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
  for (int lag = 0; lag <= CORR_MAX_LAG; lag++) {
    correlation[lag] = 0.0;
    rawCorr[lag] = 0.0;
  }
  smoothedValid = false;
  baselineBPM = 0.0;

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